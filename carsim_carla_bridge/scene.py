"""What is around the car, handed to the control algorithm and recorded.

    control(exports, t, dt, scene)

Everything follows CarSim (docs/场景与数据接口.md has the full table):
  * global frame = CarSim's global frame (origin on the spawn point, x along
    its heading, y LEFT, z up), the frame of the exports Xo / Yo / Yaw;
  * ego frame = CarSim's vehicle frame, origin at the CarSim reference point
    (the point Xo / Yo describe), x forward, y left;
  * units = the CarSim export units set on the "CarSim 动力学" page
    (speeds km/h or m/s, angles deg or rad); lengths m.

Obstacles are CARLA vehicles and walkers, the parked cars that are part of
the map, and props placed as obstacles (type "static": the 测试场景 cones and
barriers, any static.prop actor), within RANGE_M of the ego. The algorithm gets the keys selected
in "scene" (ego / objects / lane), the records keep the ones in
"scene" -> "record" (two separate lists).
"""

import csv
import math
import os
import queue
import shutil
import time

import numpy as np

import carla

import rig as rigmod
import settings as st
from bridge import anchor_frame, front_axle_local
from coords import euler_from_rot, rot_zyx

RANGE_M = 50.0
LANE_STEP_M = 2.0
EVENT_TYPES = ("collision", "lane_invasion")
MAP_VEHICLES = ("Car", "Truck", "Bus", "Motorcycle", "Bicycle")  # parked cars modelled into the map

EGO_KEYS = ("X", "Y", "Z", "Yaw", "Vx_global", "Vy_global", "Speed", "length", "width", "height")
OBJECT_KEYS = ("id", "type", "parked", "model", "length", "width", "height", "X", "Y", "Z", "Yaw",
               "Vx_global", "Vy_global", "Speed", "rel_x", "rel_y", "rel_yaw", "rel_vx", "rel_vy", "dist", "gap")
LANE_KEYS = ("width", "offset", "heading_err", "curvature", "center_rel", "center_global", "center_curvature",
             "left_marking", "right_marking", "left_lane", "right_lane", "speed_limit", "in_junction",
             "junction_dist", "light_state", "light_dist")
LANE_LISTS = ("center_rel", "center_global", "center_curvature")  # not in the CSV files
ALWAYS_OBJECT_KEYS = ("id", "type")  # needed to tell objects apart


def _wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def _corners(cx, cy, yaw, hl, hw):
    c, s = math.cos(yaw), math.sin(yaw)
    ch, sh = c * hl, s * hl
    cw, sw = c * hw, s * hw
    return ((cx + ch - sw, cy + sh + cw),
            (cx + ch + sw, cy + sh - cw),
            (cx - ch + sw, cy - sh - cw),
            (cx - ch - sw, cy - sh + cw))


def _overlap(pa, pb):
    """Convex polygons intersect (separating axis test)."""
    a0, a1, a2, a3 = pa
    b0, b1, b2, b3 = pb
    a0x, a0y = a0
    a1x, a1y = a1
    a2x, a2y = a2
    a3x, a3y = a3
    b0x, b0y = b0
    b1x, b1y = b1
    b2x, b2y = b2
    b3x, b3y = b3
    # Rectangles only have 2 unique edge normals each (opposite edges are parallel).
    for nx, ny in ((a0y - a1y, a1x - a0x), (a1y - a2y, a2x - a1x),
                   (b0y - b1y, b1x - b0x), (b1y - b2y, b2x - b1x)):
        p0 = nx * a0x + ny * a0y
        p1 = nx * a1x + ny * a1y
        p2 = nx * a2x + ny * a2y
        p3 = nx * a3x + ny * a3y
        amin = p0 if p0 < p1 else p1
        if p2 < amin:
            amin = p2
        if p3 < amin:
            amin = p3
        amax = p0 if p0 > p1 else p1
        if p2 > amax:
            amax = p2
        if p3 > amax:
            amax = p3
        q0 = nx * b0x + ny * b0y
        q1 = nx * b1x + ny * b1y
        q2 = nx * b2x + ny * b2y
        q3 = nx * b3x + ny * b3y
        bmin = q0 if q0 < q1 else q1
        if q2 < bmin:
            bmin = q2
        if q3 < bmin:
            bmin = q3
        bmax = q0 if q0 > q1 else q1
        if q2 > bmax:
            bmax = q2
        if q3 > bmax:
            bmax = q3
        if amax < bmin or bmax < amin:
            return False
    return True


def _seg_dist_sq(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        ex, ey = px - ax, py - ay
        return ex * ex + ey * ey
    t = ((px - ax) * dx + (py - ay) * dy) / denom
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    ex = px - ax - t * dx
    ey = py - ay - t * dy
    return ex * ex + ey * ey


def _seg_dist(p, a, b):
    return math.sqrt(_seg_dist_sq(p[0], p[1], a[0], a[1], b[0], b[1]))


def box_gap(pa, pb):
    """Shortest distance between two rectangles in the plane; 0 when they touch."""
    if _overlap(pa, pb):
        return 0.0
    best = 1e30
    b0, b1, b2, b3 = pb
    for px, py in pa:
        d = _seg_dist_sq(px, py, b0[0], b0[1], b1[0], b1[1])
        if d < best:
            best = d
        d = _seg_dist_sq(px, py, b1[0], b1[1], b2[0], b2[1])
        if d < best:
            best = d
        d = _seg_dist_sq(px, py, b2[0], b2[1], b3[0], b3[1])
        if d < best:
            best = d
        d = _seg_dist_sq(px, py, b3[0], b3[1], b0[0], b0[1])
        if d < best:
            best = d
    a0, a1, a2, a3 = pa
    for px, py in pb:
        d = _seg_dist_sq(px, py, a0[0], a0[1], a1[0], a1[1])
        if d < best:
            best = d
        d = _seg_dist_sq(px, py, a1[0], a1[1], a2[0], a2[1])
        if d < best:
            best = d
        d = _seg_dist_sq(px, py, a2[0], a2[1], a3[0], a3[1])
        if d < best:
            best = d
        d = _seg_dist_sq(px, py, a3[0], a3[1], a0[0], a0[1])
        if d < best:
            best = d
    return math.sqrt(best)


def map_vehicles(world):
    """Parked cars modelled into the map (environment objects, not actors):
    [(id, label e.g. "Car", box centre (CARLA world, m), yaw (deg), half extent (m))]."""
    out = []
    for lab in MAP_VEHICLES:
        L = getattr(carla.CityObjectLabel, lab, None)
        if L is None:
            continue
        for o in world.get_environment_objects(L):
            b = o.bounding_box
            out.append((o.id, lab, (b.location.x, b.location.y, b.location.z), b.rotation.yaw,
                        (b.extent.x, b.extent.y, b.extent.z)))
    return out


class Units:
    """CarSim's export units (settings "carsim" -> "units")."""

    def __init__(self, units):
        units = units or {}
        self.speed = 3.6 if units.get("speed", "km/h") == "km/h" else 1.0   # from m/s
        self.angle = 1.0 if units.get("angle", "deg") == "deg" else math.pi / 180.0  # from deg
        self.rate = 1.0 if units.get("rate", "deg/s") == "deg/s" else math.pi / 180.0  # from deg/s


class SceneProvider:
    """Builds the scene after every world tick (all keys, CarSim frames and
    units); view() is the selected part the algorithm gets. Also runs the
    rig sensors the algorithm or the data collector needs (one set for both)."""

    def __init__(self, world, ego, d, anchor=None, ref_local=None, sensor_cfgs=()):
        """anchor: carla.Transform of CarSim's origin (the spawn point; the
        ego's pose when None); ref_local: CarSim reference point in the CARLA
        vehicle frame (front axle on the ground when None)."""
        s = st.default_dict()["scene"]
        s.update(d.get("scene") or {})
        self.world, self.ego, self.s = world, ego, s
        self.frame_dt = float(d["sync"]["frame_dt"])
        self.units = Units(d["carsim"].get("units"))
        # Handed to the algorithm as scene["units"]: what exports and scene use.
        self.unit_names = {**st.default_dict()["carsim"]["units"], **(d["carsim"].get("units") or {})}
        self.anchor_tf = None
        self._anchor_src = anchor
        self.ref_local = None if ref_local is None else np.asarray(ref_local, dtype=float)
        self.sensor_cfgs = [c for c in sensor_cfgs if c.get("enabled", True)]
        self.algo_sensors = set(s.get("sensors") or [])
        self.actors, self.queues = [], []
        self.datas, self.frame = [], None   # raw rig data of the last frame (collector)
        self.errors = []
        self.latest = self._view = self._record_view = None
        self._kinds = {}                    # actor id -> (type, model, bbox) or None
        self._parked = []                   # map parked cars: (id, model, centre world, yaw, extent)
        self._touching = set()
        self.velocity_overrides = {}        # actor id -> (vx, vy, vz) world m/s: the 测试场景's moving actors
        self._yaw = None                    # ego yaw, continuous like CarSim's (not wrapped)

    # --------------------------------------------------------------- lifecycle
    def start(self):
        """Spawn the rig sensors. The first scene is the update() after the
        next tick, so it has a frame number and the sensors' data."""
        w = self.world
        self.map = w.get_map()
        src = self._anchor_src or self.ego.get_transform()
        self.anchor = anchor_frame(self.map, src)
        R = self.anchor.R
        self._anchor_yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        self._to_local = R.T
        self._g_cache = None  # lazily populated (ox, oy, oz, r00..r22)
        if self.ref_local is None:
            self.ref_local = front_axle_local(self.ego)
        eb = self.ego.bounding_box
        self._ego_ext = (eb.extent.x, eb.extent.y, eb.extent.z)
        # Ego box centre in the ego frame (CarSim axes: y left).
        self._ego_box = (eb.location.x - self.ref_local[0], -(eb.location.y - self.ref_local[1]))
        if "parked" in (self.s.get("object_types") or []):
            self._parked = [(i, "map." + lab, c, yaw, ext) for i, lab, c, yaw, ext in map_vehicles(w)]
        bl = w.get_blueprint_library()
        for c in self.sensor_cfgs:
            bp = bl.find(rigmod.SENSOR_BLUEPRINTS[c["type"]])
            for k, v in c.get("attributes", {}).items():
                if bp.has_attribute(k):
                    bp.set_attribute(k, str(v))
            if c["type"] == "lidar" and bp.has_attribute("rotation_frequency"):
                bp.set_attribute("rotation_frequency", str(1.0 / self.frame_dt))  # one sweep per frame
            tf = rigmod.mount_transform(c, self.ref_local)
            a = w.spawn_actor(bp, tf, attach_to=self.ego)
            q = queue.Queue()
            a.listen(q.put)
            self.actors.append(a)
            self.queues.append(q)

    def stop(self):
        for a in self.actors:
            try:
                a.stop()
                a.destroy()
            except RuntimeError:
                pass
        self.actors, self.queues = [], []

    # --------------------------------------------------------------- frames
    def _ensure_g_cache(self):
        gc = getattr(self, "_g_cache", None)
        if gc is None:
            tl = self._to_local
            o = self.anchor.origin
            gc = (float(o[0]), float(o[1]), float(o[2]),
                  float(tl[0, 0]), float(tl[0, 1]), float(tl[0, 2]),
                  float(tl[1, 0]), float(tl[1, 1]), float(tl[1, 2]),
                  float(tl[2, 0]), float(tl[2, 1]), float(tl[2, 2]))
            self._g_cache = gc
        return gc

    def _global(self, x, y, z):
        """CARLA world point -> CarSim global frame (m)."""
        ox, oy, oz, r00, r01, r02, r10, r11, r12, r20, r21, r22 = self._ensure_g_cache()
        dx, dy, dz = x - ox, y - oy, z - oz
        return (r00 * dx + r01 * dy + r02 * dz,
                -(r10 * dx + r11 * dy + r12 * dz),
                r20 * dx + r21 * dy + r22 * dz)

    def _global_vec(self, vx, vy, vz):
        _, _, _, r00, r01, r02, r10, r11, r12, _, _, _ = self._ensure_g_cache()
        return (r00 * vx + r01 * vy + r02 * vz,
                -(r10 * vx + r11 * vy + r12 * vz))

    def _global_yaw(self, carla_yaw):
        return _wrap(-(carla_yaw - self._anchor_yaw))

    # -------------------------------------------------------------- per frame
    def update(self, frame, t=0.0, ego_velocity=None):
        """Call right after world.tick() (frame = its return value), t = CarSim time."""
        if frame is not None:
            self.frame, self.datas = frame, self._fetch(frame)
        su, au = self.units.speed, self.units.angle
        snap = self.world.get_snapshot()
        es = snap.find(self.ego.id)
        if es is None and self.latest is not None:
            # The ego left the world (fell off the map, deleted): the backend
            # ends the run; never report a scene around a stale pose.
            return self.latest
        etf = es.get_transform() if es is not None else self.ego.get_transform()
        ev = ego_velocity if ego_velocity is not None else \
            es.get_velocity() if es is not None else self.ego.get_velocity()
        rw = etf.transform(carla.Location(*map(float, self.ref_local)))  # reference point, world
        self.ref_pose = (rw.x, rw.y, rw.z, etf.rotation.yaw)  # CARLA world: the algorithm's ego frame (draw_lines)
        EX, EY, EZ = self._global(rw.x, rw.y, rw.z)
        eyaw = self._global_yaw(etf.rotation.yaw)
        # Continuous like CarSim's Yaw export (it keeps counting past +-180).
        self._yaw = eyaw if self._yaw is None else self._yaw + _wrap(eyaw - self._yaw)
        evx, evy = self._global_vec(ev.x, ev.y, ev.z)
        # Pitch (+ = nose down) and roll (+ = right side down) like CarSim's
        # exports, in the global frame: for the GUI's pose readout (gui_view)
        # only, not in EGO_KEYS (never handed to the algorithm or recorded).
        er = etf.rotation
        _, pitch, roll = euler_from_rot(self._to_local @ rot_zyx(er.yaw, er.pitch, er.roll))
        ps = math.radians(eyaw)
        cp, sp = math.cos(ps), math.sin(ps)

        def rel(dx, dy):
            return cp * dx + sp * dy, -sp * dx + cp * dy

        el, ew, eh = self._ego_ext
        ego_poly = _corners(self._ego_box[0], self._ego_box[1], 0.0, el, ew)
        scene = {"t": t, "frame": frame,
                 "ego": {"X": EX, "Y": EY, "Z": EZ, "Yaw": self._yaw * au, "Vx_global": evx * su, "Vy_global": evy * su,
                         "Speed": math.hypot(evx, evy) * su, "length": 2 * el, "width": 2 * ew, "height": 2 * eh,
                         "Pitch": -pitch * au, "Roll": roll * au}}
        types = set(self.s.get("object_types") or [])
        objs = []

        def add(oid, kind, parked, model, ext, c, yaw_g, vg):
            X, Y, Z = c
            x, y = rel(X - EX, Y - EY)
            dist = math.hypot(x, y)
            if dist > RANGE_M:
                return
            ryaw = _wrap(yaw_g - eyaw)
            rvx, rvy = rel(vg[0] - evx, vg[1] - evy)
            gap = box_gap(ego_poly, _corners(x, y, math.radians(ryaw), ext[0], ext[1]))
            objs.append({"id": oid, "type": kind, "parked": parked, "model": model,
                         "length": 2 * ext[0], "width": 2 * ext[1], "height": 2 * ext[2],
                         "X": X, "Y": Y, "Z": Z, "Yaw": yaw_g * au,
                         "Vx_global": vg[0] * su, "Vy_global": vg[1] * su, "Speed": math.hypot(*vg) * su,
                         "rel_x": x, "rel_y": y, "rel_yaw": ryaw * au, "rel_vx": rvx * su, "rel_vy": rvy * su,
                         "dist": dist, "gap": gap, "_z0": Z - ext[2] - EZ, "_z1": Z + ext[2] - EZ})

        if types & {"vehicle", "walker", "static"}:
            for a in snap:
                if a.id == self.ego.id:
                    continue
                k = self._kinds.get(a.id, False)
                if k is False:
                    k = self._kind(a.id)
                    if k is not False:  # False: not known to the client yet, ask again next frame
                        self._kinds[a.id] = k
                if not k or k[0] not in types:  # None: not an obstacle; False: not known yet
                    continue
                kind, model, bb = k
                tf = a.get_transform()
                # (transform() overwrites the point it is given: pass a copy)
                cw = tf.transform(carla.Location(bb.location.x, bb.location.y, bb.location.z))
                if cw.distance(rw) > RANGE_M + 10.0:
                    continue
                v = self.velocity_overrides.get(a.id) if self.velocity_overrides else None
                v = carla.Vector3D(*v) if v is not None else a.get_velocity()
                add(a.id, kind, False, model, (bb.extent.x, bb.extent.y, bb.extent.z),
                    self._global(cw.x, cw.y, cw.z), self._global_yaw(tf.rotation.yaw + bb.rotation.yaw),
                    self._global_vec(v.x, v.y, v.z))
        for oid, model, c, yaw, ext in self._parked:
            if math.hypot(c[0] - rw.x, c[1] - rw.y) > RANGE_M + 10.0:
                continue
            add(oid, "vehicle", True, model, ext, self._global(*c), self._global_yaw(yaw), (0.0, 0.0))
        objs.sort(key=lambda o: o["dist"])
        scene["objects"] = objs
        scene["collisions"] = self._collisions(objs, eh)
        for o in objs:
            del o["_z0"], o["_z1"]
        if self.s.get("lane") or (self.s.get("record") or {}).get("lane"):
            scene["lane"] = self._lane(rw, eyaw, EX, EY, rel)
        if any(c["name"] in self.algo_sensors for c in self.sensor_cfgs):
            scene["sensors"] = {c["name"]: {"type": c["type"], "data": self._convert(c, d)}
                                for c, d in zip(self.sensor_cfgs, self.datas or [None] * len(self.sensor_cfgs))
                                if c["name"] in self.algo_sensors}
        self.latest, self._view, self._record_view = scene, None, None
        return scene

    def _select(self, sel, sensors):
        sc = self.latest
        v = {"t": sc["t"], "frame": sc["frame"],
             "ego": {k: sc["ego"][k] for k in sel.get("ego") or () if k in EGO_KEYS and k in sc["ego"]}}
        keys = [k for k in OBJECT_KEYS if k in ALWAYS_OBJECT_KEYS or k in (sel.get("objects") or ())]
        v["objects"] = [{k: o[k] for k in keys} for o in sc["objects"]]
        if sel.get("lane") and "lane" in sc:
            v["lane"] = None if sc["lane"] is None else {k: sc["lane"][k] for k in sel["lane"] if k in sc["lane"]}
        if self.s.get("collision", "log") != "off":
            v["collisions"] = sc["collisions"]
        if sensors and "sensors" in sc:
            v["sensors"] = sc["sensors"]
        return v

    def view(self):
        """The keys of the latest scene selected for the algorithm."""
        if self._view is None and self.latest is not None:
            self._view = self._select(self.s, True)
            self._view["units"] = dict(self.unit_names)  # always, not a selection
        return self._view

    def record_view(self):
        """The keys of the latest scene selected for the records (no sensor data)."""
        if self._record_view is None and self.latest is not None:
            self._record_view = self._select(self.s.get("record") or {}, False)
        return self._record_view

    def _kind(self, actor_id):
        a = self.world.get_actor(actor_id)
        if a is None:
            return False
        t = a.type_id
        if t.startswith("vehicle."):
            return "vehicle", t, a.bounding_box
        if t.startswith("walker.pedestrian"):
            return "walker", t, a.bounding_box
        if t.startswith("static.prop."):  # placed as an obstacle (测试场景 cones / barriers)
            return "static", t, a.bounding_box
        return None

    def _collisions(self, objs, eh):
        """Objects touching the ego's box (CarSim's car drives through them in CARLA)."""
        hits, touching = [], set()
        for o in objs:
            if o["gap"] > 0.0 or o["_z0"] > 2 * eh or o["_z1"] < 0.05:  # apart, above or below the car (bridges)
                continue
            touching.add(o["id"])
            hits.append({"id": o["id"], "type": o["type"], "model": o["model"], "new": o["id"] not in self._touching})
        self._touching = touching
        return hits

    def _lane(self, rw, eyaw, EX, EY, rel):
        wp = self.map.get_waypoint(rw, project_to_road=True, lane_type=carla.LaneType.Driving)
        if wp is None or wp.transform.location.distance(rw) > wp.lane_width / 2 + 1.5:
            return None  # not on a driving lane (parking lot, off the road)
        au, su = self.units.angle, self.units.speed
        want = set(self.s.get("lane") or ()) | set((self.s.get("record") or {}).get("lane") or ())
        if not want:
            want = set(LANE_KEYS)
        walk_full = bool(want & {"center_rel", "center_global", "center_curvature", "junction_dist"})
        walk_cap = RANGE_M if walk_full else (LANE_STEP_M if "curvature" in want else 0.0)
        wps, cur, d = [wp], wp, 0.0
        while d + LANE_STEP_M <= walk_cap + 1e-6:
            nxt = cur.next(LANE_STEP_M)
            if not nxt:
                break
            # At a split, keep the branch that turns least.
            cur = min(nxt, key=lambda n: abs(_wrap(n.transform.rotation.yaw - cur.transform.rotation.yaw)))
            wps.append(cur)
            d += LANE_STEP_M
        glob = [self._global(p.transform.location.x, p.transform.location.y, p.transform.location.z)[:2] for p in wps]
        yaws = [self._global_yaw(p.transform.rotation.yaw) for p in wps]
        curv = [math.radians(_wrap(yaws[i + 1] - yaws[i])) / LANE_STEP_M for i in range(len(wps) - 1)]
        curv.append(curv[-1] if curv else 0.0)
        _, ly = rel(glob[0][0] - EX, glob[0][1] - EY)
        junction = next((i * LANE_STEP_M for i, p in enumerate(wps) if p.is_junction), None) if walk_full else (0.0 if wp.is_junction else None)

        def side(n):
            if n is None or n.lane_type != carla.LaneType.Driving:
                return "none"
            return "same" if (n.lane_id > 0) == (wp.lane_id > 0) else "opposite"

        def marking(m):
            name = str(m.type)
            return "None" if name.upper() == "NONE" else name

        light, light_dist = None, None
        if want & {"light_state", "light_dist"}:
            try:
                lms = wp.get_landmarks_of_type(RANGE_M, "1000001", False)
                for lm in sorted(lms, key=lambda m: m.distance):
                    tl = self.world.get_traffic_light(lm)
                    if tl is not None:
                        state = str(tl.get_state()).lower()
                        light, light_dist = (state if state in ("red", "yellow", "green") else None), lm.distance
                        break
            except RuntimeError:
                pass
        limit = None
        if "speed_limit" in want:
            try:
                limit = float(self.ego.get_speed_limit()) / 3.6 * su
            except RuntimeError:
                limit = None
        return {"width": wp.lane_width, "offset": -ly,
                "heading_err": _wrap(eyaw - yaws[0]) * au, "curvature": curv[0],
                "center_rel": [list(rel(X - EX, Y - EY)) for X, Y in glob] if walk_full else [],
                "center_global": [list(p) for p in glob] if "center_global" in want else [],
                "center_curvature": curv if "center_curvature" in want else [],
                "left_marking": marking(wp.left_lane_marking) if "left_marking" in want else "None",
                "right_marking": marking(wp.right_lane_marking) if "right_marking" in want else "None",
                "left_lane": side(wp.get_left_lane()) if "left_lane" in want else "none",
                "right_lane": side(wp.get_right_lane()) if "right_lane" in want else "none",
                "speed_limit": limit, "in_junction": wp.is_junction, "junction_dist": junction,
                "light_state": light, "light_dist": light_dist}


    # ------------------------------------------------------------------ sensors
    def _fetch(self, frame):
        """Raw data of every rig sensor for this frame (None if it never came)."""
        datas = []
        for c, q in zip(self.sensor_cfgs, self.queues):
            if c["type"] in EVENT_TYPES:  # fire now and then: take what is there
                ev = []
                while True:
                    try:
                        d = q.get_nowait()
                    except queue.Empty:
                        break
                    if d.frame <= frame:
                        ev.append(d)
                datas.append(ev or None)
                continue
            d, deadline = None, time.time() + 5.0
            while time.time() < deadline:
                try:
                    d = q.get(timeout=max(0.01, deadline - time.time()))
                except queue.Empty:
                    break
                if d.frame >= frame:
                    break
            if d is None or d.frame != frame:
                self.errors.append("%s: 第 %d 帧数据缺失" % (c["name"], frame))
                del self.errors[:-100]
                d = None
            datas.append(d)
        return datas

    def _convert(self, c, d):
        """numpy / dict view of one measurement, CarSim axes (x forward,
        y left, z up) and CarSim units (see docs/场景与数据接口.md 4.6)."""
        if d is None:
            return None
        kind, su, au = c["type"], self.units.speed, self.units.angle
        if kind in rigmod.CAMERA_TYPES:
            bgra = np.frombuffer(d.raw_data, dtype=np.uint8).reshape(d.height, d.width, 4)
            if kind == "depth":
                return depth_m(bgra, c)
            if kind == "semantic":
                return bgra[:, :, 2].copy()
            return np.ascontiguousarray(bgra[:, :, 2::-1])
        if kind == "lidar":
            return lidar_iso(d.raw_data)
        if kind == "radar":
            return radar_iso(d.raw_data, su, au)
        if kind in ("imu", "gnss"):
            return imu_gnss(kind, d, self.units)
        out = []
        for ev in d:
            e = {"frame": ev.frame}
            other = getattr(ev, "other_actor", None)
            if other is not None:
                e["other_id"], e["other_model"] = other.id, other.type_id
            if hasattr(ev, "crossed_lane_markings"):
                e["markings"] = [str(m.type) for m in ev.crossed_lane_markings]
            out.append(e)
        return out


def depth_m(bgra, cfg):
    """CARLA's depth encoding -> metres, clipped at the camera's max_distance."""
    b = bgra.astype(np.float32)
    m = (b[:, :, 2] + b[:, :, 1] * 256.0 + b[:, :, 0] * 65536.0) / (256.0 ** 3 - 1) * 1000.0
    far = float(cfg.get("attributes", {}).get("max_distance", 0) or 0)
    return np.minimum(m, far) if far > 0 else m


def lidar_iso(raw):
    """CARLA lidar buffer -> N x 4 float32 [x forward, y LEFT, z up, intensity]."""
    p = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4).copy()
    p[:, 1] *= -1.0
    return p


def radar_iso(raw, speed_unit=3.6, angle_unit=1.0):
    """CARLA radar buffer -> N x 4 float32 [distance m, azimuth (+ left),
    elevation (+ up), radial velocity (< 0 = approaching)]; angles and speed
    in CarSim units."""
    p = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4)  # velocity, azimuth, altitude, depth (rad, m/s)
    if not len(p):
        return np.zeros((0, 4), np.float32)
    return np.stack([p[:, 3], -np.degrees(p[:, 1]) * angle_unit, np.degrees(p[:, 2]) * angle_unit,
                     p[:, 0] * speed_unit], axis=1).astype(np.float32)


def imu_gnss(kind, d, units):
    """An IMU / GNSS measurement in CarSim axes (x forward, y left, z up) and
    units (Units), as the algorithm gets it (docs/场景与数据接口.md 4.6).
    accel stays m/s^2 with gravity; compass is CARLA's heading from north,
    clockwise (not CarSim's Yaw). On stock CARLA the gyro reads 0."""
    if d is None:
        return None
    if kind == "imu":
        a, g, ru = d.accelerometer, d.gyroscope, units.rate
        return {"accel": [a.x, -a.y, a.z], "gyro": [math.degrees(-g.x) * ru, math.degrees(g.y) * ru,
                                                     math.degrees(-g.z) * ru],
                "compass": math.degrees(d.compass) * units.angle}
    return {"lat": d.latitude, "lon": d.longitude, "alt": d.altitude}


# ----------------------------------------------------------------- recording
def _csv_nums(values):
    """Floats with 8 significant digits (float32 keeps about 7) instead of the
    17 csv.writer prints: about half the file size."""
    return [float("%.8g" % v) if isinstance(v, (float, np.floating)) else v for v in values]


class Recorder:
    """The selected scene keys and CarSim exports as CSV files, one row per
    sample (per object in the objects file). paths: {"main", "objects",
    "lane"}; the lane file only when scalar lane keys are selected. A run
    writes them into a folder of its own (session.run_dir)."""

    def __init__(self, paths, settings, export_names, n_actions=0, min_free_gb=None):
        """settings: the "scene" settings; the keys come from its "record" part.
        n_actions: how many CarSim imports control() returns (main file
        columns u1..un; none with CARLA dynamics).
        min_free_gb: once a second, check the free disk space; below it the
        files are closed and no more rows are written (stopped says why)."""
        s = dict(settings.get("record") or {}, exports_all=settings.get("exports_all", True),
                 exports=settings.get("exports") or [])
        self.ego_keys = [k for k in EGO_KEYS if k in (s.get("ego") or ())]
        self.obj_keys = [k for k in OBJECT_KEYS if k in ALWAYS_OBJECT_KEYS or k in (s.get("objects") or ())]
        self.lane_keys = [k for k in LANE_KEYS if k in (s.get("lane") or ()) and k not in LANE_LISTS]
        self.exports = list(export_names) if s.get("exports_all", True) else \
            [n for n in export_names if n in (s.get("exports") or ())]
        self.n_actions = int(n_actions or 0)
        self.files = []
        self._paths = dict(paths)
        self.debug, self.debug_names, self.debug_new = None, [], set()  # <log>_debug.csv (self.debug of the algorithm)
        self.min_free_gb = min_free_gb
        self.stopped = ""
        self._disk_checked = None  # time.monotonic() of the last free-space check
        try:
            self._open(paths)
        except BaseException:
            self.close()  # the files opened before the one that failed
            raise

    def _open(self, paths):
        def open_csv(path, header):
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            f = open(path, "w", newline="", encoding="utf-8")
            w = csv.writer(f)
            w.writerow(header)
            self.files.append(f)
            return w
        self.main = open_csv(paths["main"], ["t", "frame"] + ["ego_" + k for k in self.ego_keys] + self.exports
                             + ["u%d" % (i + 1) for i in range(self.n_actions)])
        self.obj = open_csv(paths["objects"], ["t", "frame"] + self.obj_keys)
        self.lane = open_csv(paths["lane"], ["t", "frame"] + self.lane_keys) if self.lane_keys else None
        self.paths = [f.name for f in self.files]

    @staticmethod
    def run_paths(log_path):
        base = os.path.splitext(log_path)[0]
        return {"main": log_path, "objects": base + "_objects.csv", "lane": base + "_lane.csv",
                "debug": base + "_debug.csv"}

    def write(self, scene, exports, action=None, debug=None):
        """action: the control() output held over the step that led to this
        sample (None at t0, before the first call): columns u1..un. debug: the
        algorithm's self.debug values ({name: number}): <log>_debug.csv, its
        columns the names of the first one (later names: debug_new, not written)."""
        if self.stopped or self._disk_low():
            return
        if debug:
            if self.debug is None and self._paths.get("debug"):
                self.debug_names = list(debug)
                f = open(self._paths["debug"], "w", newline="", encoding="utf-8")
                self.files.append(f)
                self.debug = csv.writer(f)
                self.debug.writerow(["t", "frame"] + self.debug_names)
            if self.debug is not None:
                self.debug_new.update(k for k in debug if k not in self.debug_names)
                self.debug.writerow([round(scene["t"], 6), scene["frame"]] + _csv_nums([debug.get(k) for k in self.debug_names]))
        t, fr = round(scene["t"], 6), scene["frame"]
        e = scene["ego"]
        u = list(action or [])[:self.n_actions]
        self.main.writerow([t, fr] + _csv_nums([e.get(k) for k in self.ego_keys] + [exports.get(n) for n in self.exports]
                                               + u) + [None] * (self.n_actions - len(u)))
        for o in scene["objects"]:
            self.obj.writerow([t, fr] + _csv_nums([o.get(k) for k in self.obj_keys]))
        if self.lane is not None and scene.get("lane"):
            self.lane.writerow([t, fr] + _csv_nums([scene["lane"].get(k) for k in self.lane_keys]))

    def _disk_low(self):
        """Less than min_free_gb left (checked once a second)? Then stop writing."""
        if self.min_free_gb is None:
            return False
        now = time.monotonic()
        if self._disk_checked is not None and now - self._disk_checked < 1.0:
            return False
        self._disk_checked = now
        try:
            free = shutil.disk_usage(os.path.dirname(os.path.abspath(self.paths[0]))).free / 1e9
        except OSError:  # the drive went away
            free = None
        if free is not None and free >= self.min_free_gb:
            return False
        self.stopped = ("磁盘只剩 %.1f GB（需保留 %.0f GB），运行记录已停止写入，仿真继续" % (free, self.min_free_gb)
                        if free is not None else "运行记录所在的盘已不可用，运行记录已停止写入，仿真继续")
        self.close()
        return True

    def selected_exports(self, exports):
        return {n: exports.get(n) for n in self.exports}

    def flush(self):
        for f in self.files:
            f.flush()

    def close(self):
        for f in self.files:
            try:
                f.close()
            except OSError:
                pass
        self.files = []


class RunKpi:
    """Key figures of a run in CarSim units (lengths m, times s, angles in
    the export unit), from the whole scene at the run record's sample steps
    (every key, whatever the record keeps) and the CarSim exports; contacts
    at every step, like the collision lines in the output."""

    def __init__(self, period, collisions=True, angle="deg", speed="km/h"):
        self.period = float(period)  # s between two samples
        self.to_rad = math.pi / 180.0 if angle == "deg" else 1.0  # rel_yaw is in the export angle unit
        self.to_ms = 1.0 / 3.6 if speed == "km/h" else 1.0       # Speed / rel_vx are in the export speed unit
        # Comfort and safety (m/s², m/s³, s): the ego speed differenced over the sample period; the
        # time to collision with what is ahead in its path and closing in (gap / closing speed).
        self.ttc_min = self.accel_max = self.decel_max = self.jerk_max = None
        self._v = self._a = None
        self.samples = 0
        self.t_start = self.t_end = None
        self.lane_n = self.no_lane_n = 0
        self.off_sq = 0.0
        self.off_max = self.head_max = self.gap_min = self.ay_max = None
        self.distance, self._xy = 0.0, None
        self.collisions = 0 if collisions else None  # None: not checked (collision "off")
        self.first_collision = None                  # (t, model)

    def step(self, t, new):
        """Every step: its time and the contacts that began in it."""
        self.t_end = t
        if new and self.collisions is not None:
            if self.first_collision is None:
                self.first_collision = (t, new[0]["model"])
            self.collisions += len(new)

    def sample(self, scene, exports):
        """A sample step: the full scene (SceneProvider.latest) and the exports."""
        self.samples += 1
        if self.t_start is None:
            self.t_start = scene["t"]
        ego = scene["ego"]
        if "X" in ego and "Y" in ego:
            if self._xy is not None:
                self.distance += math.hypot(ego["X"] - self._xy[0], ego["Y"] - self._xy[1])
            self._xy = (ego["X"], ego["Y"])
        if "lane" in scene:  # there when lane keys are ticked (for the algorithm or the record)
            lane = scene["lane"]
            if lane is None:  # not on a driving lane
                self.no_lane_n += 1
            else:
                self.lane_n += 1
                off, head = abs(lane["offset"]), abs(lane["heading_err"])
                self.off_sq += off * off
                self.off_max = off if self.off_max is None else max(self.off_max, off)
                self.head_max = head if self.head_max is None else max(self.head_max, head)
        v = ego.get("Speed")
        if v is not None:
            v *= self.to_ms
            if self._v is not None and self.period > 0:
                a = (v - self._v) / self.period
                self.accel_max = max(a, self.accel_max if self.accel_max is not None else 0.0)
                self.decel_max = max(-a, self.decel_max if self.decel_max is not None else 0.0)
                if self._a is not None:
                    j = abs(a - self._a) / self.period
                    self.jerk_max = j if self.jerk_max is None else max(self.jerk_max, j)
                self._a = a
            self._v = v
        half = ego.get("width", 0.0) / 2.0
        for o in scene.get("objects") or ():
            # Ahead in the ego's own path: in front of the reference point, its box
            # (turned by rel_yaw, e.g. crossing) overlapping the ego's width.
            ry = o["rel_yaw"] * self.to_rad
            side = abs(o["length"] / 2.0 * math.sin(ry)) + abs(o["width"] / 2.0 * math.cos(ry))
            if o["rel_x"] > 0.0 and abs(o["rel_y"]) - side < half:
                self.gap_min = o["gap"] if self.gap_min is None else min(self.gap_min, o["gap"])
                closing = -o.get("rel_vx", 0.0) * self.to_ms
                if closing > 0.1:
                    ttc = max(o["gap"], 0.0) / closing
                    self.ttc_min = ttc if self.ttc_min is None else min(self.ttc_min, ttc)
        ay = exports.get("Ay")
        if ay is not None:
            self.ay_max = abs(ay) if self.ay_max is None else max(self.ay_max, abs(ay))

    def result(self):
        """The figures; None = nothing to measure (no lane data, nothing
        ahead, collisions not checked). ay_max only with an Ay export."""
        g = lambda v: None if v is None else float("%.6g" % v)
        fc = self.first_collision or (None, None)
        k = {"samples": self.samples, "sample_period": g(self.period),
             "lane_offset_rms": g(math.sqrt(self.off_sq / self.lane_n)) if self.lane_n else None,
             "lane_offset_max": g(self.off_max), "heading_err_max": g(self.head_max),
             "time_off_lane": g(self.no_lane_n * self.period) if self.lane_n + self.no_lane_n else None,
             "collisions": self.collisions, "first_collision_t": g(fc[0]), "first_collision_with": fc[1],
             "min_gap_ahead": g(self.gap_min), "distance": g(self.distance),
             "ttc_min": g(self.ttc_min), "accel_max": g(self.accel_max), "decel_max": g(self.decel_max),
             "jerk_max": g(self.jerk_max)}
        if self.ay_max is not None:
            k["ay_max"] = g(self.ay_max)
        return k


def kpi_text(k, angle="deg"):
    """RunKpi.result() in one line for the output window."""
    parts = []
    if k["lane_offset_rms"] is not None:
        parts.append("车道偏移 RMS %.2f m、最大 %.2f m，航向偏差最大 %.3g %s" % (
            k["lane_offset_rms"], k["lane_offset_max"], k["heading_err_max"], angle))
    if k["time_off_lane"] is not None:
        parts.append("不在车道上 %.1f s" % k["time_off_lane"])
    else:
        parts.append("没有车道数据（“场景信息”页车道一栏没有勾选）")
    if k["collisions"] is not None:
        parts.append("碰撞 %d 次%s" % (k["collisions"], "（第一次 t = %.2f s，%s）" % (
            k["first_collision_t"], k["first_collision_with"]) if k["collisions"] else ""))
    parts.append("前方最小间距 %.2f m" % k["min_gap_ahead"] if k["min_gap_ahead"] is not None else "前方没有目标")
    if k.get("ttc_min") is not None:
        parts.append("最小 TTC %.2f s" % k["ttc_min"])
    if k.get("decel_max") is not None:
        parts.append("最大加速 %.2f / 减速 %.2f m/s²、最大 jerk %.1f m/s³" % (
            k["accel_max"], k["decel_max"], k["jerk_max"] or 0.0))
    parts.append("行驶距离 %.1f m" % k["distance"])
    if "ay_max" in k:
        parts.append("最大 |Ay| %.3g（导出单位）" % k["ay_max"])
    return "；".join(parts)


def gui_view(scene, ego_box=(0.0, 0.0), max_objects=60):
    """Compact copy for the GUI: every object key (the display does not
    depend on the selection), no sensor arrays, rounded numbers. ego_box:
    centre of the ego's box in the ego frame (the origin is the reference point)."""
    if not scene:
        return None
    r = lambda v: round(float(v), 2) if isinstance(v, (int, float)) and not isinstance(v, bool) else v
    objs = scene["objects"]
    # Moving objects first (parked cars nearby must not push a car further
    # away out of the list), then the nearest parked ones.
    keep = [o for o in objs if not o["parked"]][:max_objects]
    keep += [o for o in objs if o["parked"]][:max_objects - len(keep)]
    keep.sort(key=lambda o: o["dist"])
    out = {"objects": [{k: (o[k] if k == "id" else r(o[k])) for k in OBJECT_KEYS} for o in keep],
           "n_objects": len(objs),
           "ego": dict({k: r(v) for k, v in scene["ego"].items()}, box_x=r(ego_box[0]), box_y=r(ego_box[1])),
           "collisions": scene.get("collisions", [])}
    lane = scene.get("lane")
    if lane:
        out["lane"] = {k: r(v) for k, v in lane.items() if k not in LANE_LISTS}
        out["lane"]["center_rel"] = [[r(p[0]), r(p[1])] for p in lane["center_rel"]]
    if "sensors" in scene:
        out["sensors"] = {n: {"type": v["type"],
                              "shape": list(getattr(v["data"], "shape", ())) or (len(v["data"]) if isinstance(v["data"], list) else None)}
                          for n, v in scene["sensors"].items()}
    return out
