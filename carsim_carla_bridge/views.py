"""Live views for the GUI viewport: several sensors on the ego streamed at
once (camera, semantic / depth / instance, lidar and radar as bird's-eye
images). Each view is one sensor; frames go to the GUI as raw RGB, or as
JPEG to a GUI that asks for it (remote: through an SSH tunnel).
"""

import base64
import io
import math
import threading
import time

import numpy as np
import carla

import rig as rigmod

# Camera mounts for the preset viewpoints (CARLA vehicle frame, metres / deg).
CAMERA_MOUNTS = {
    "chase": carla.Transform(carla.Location(x=-6.5, z=2.8), carla.Rotation(pitch=-12)),
    "hood": carla.Transform(carla.Location(x=0.6, z=1.45)),
    "wheel": carla.Transform(carla.Location(x=3.6, y=-2.6, z=0.9), carla.Rotation(pitch=-8, yaw=145)),
    "top": carla.Transform(carla.Location(z=22.0), carla.Rotation(pitch=-90)),
}


def mode_mount(mode, vehicle=None):
    """The main camera's preset viewpoint (CARLA vehicle frame): behind (chase),
    in front, left, right, straight above (top), above at an angle from the
    rear left (iso); the hood and front-wheel close-ups. front / left / right /
    iso keep their distance from the car's bounding box (a truck is longer)."""
    e = vehicle.bounding_box.extent if vehicle is not None else carla.Vector3D(2.4, 1.0, 0.75)
    T, L, R = carla.Transform, carla.Location, carla.Rotation
    if mode == "front":
        return T(L(x=e.x + 5.5, z=2.6), R(pitch=-12, yaw=180))
    if mode == "left":   # CARLA y is to the right: the left side is -y
        return T(L(y=-(e.y + 6.5), z=2.4), R(pitch=-12, yaw=90))
    if mode == "right":
        return T(L(y=e.y + 6.5, z=2.4), R(pitch=-12, yaw=-90))
    if mode == "iso":
        return T(L(x=-(e.x + 6.0), y=-(e.y + 6.0), z=2 * e.z + 7.0), R(pitch=-35, yaw=45))
    return CAMERA_MOUNTS.get(mode, CAMERA_MOUNTS["chase"])


CAMERA_KINDS = ("rgb", "depth", "semantic", "instance")
VIEW_KINDS = CAMERA_KINDS + ("lidar", "radar")  # sensors that can be shown as an image

# Height colour map for lidar points: blue (low) -> cyan -> green -> yellow -> red (high).
_STOPS = np.array([[40, 90, 255], [0, 210, 255], [60, 220, 90], [255, 220, 40], [255, 70, 50]], dtype=np.float32)
_LUT = np.stack([np.interp(np.linspace(0, 4, 256), np.arange(5), _STOPS[:, c]) for c in range(3)], 1).astype(np.uint8)


def _transform(m, vehicle=None):
    """Mount -> carla.Transform. A rig sensor's mount ("frame": "carsim") is in
    CarSim's vehicle frame, relative to the reference point "ref"."""
    if m.get("frame") == "carsim" and vehicle is not None:
        from bridge import front_axle_local
        ref = m.get("ref", "front_axle")
        ref_local = front_axle_local(vehicle) if ref == "front_axle" else [float(v) for v in ref]
        return rigmod.mount_transform(m, ref_local)
    return carla.Transform(carla.Location(float(m.get("x", 0)), float(m.get("y", 0)), float(m.get("z", 0))),
                           carla.Rotation(pitch=float(m.get("pitch", 0)), yaw=float(m.get("yaw", 0)),
                                          roll=float(m.get("roll", 0))))


def default_mount(kind, vehicle):
    """Roof-centre lidar and front-bumper radar, fitted to the vehicle."""
    bb = vehicle.bounding_box
    if kind == "lidar":
        return {"x": bb.location.x, "y": 0.0, "z": bb.location.z + bb.extent.z + 0.25}
    return {"x": bb.location.x + bb.extent.x + 0.05, "y": 0.0, "z": max(0.4, bb.location.z)}


class _Bev:
    """Bird's-eye canvas: x forward (up), y right; range rings every 10 m."""

    def __init__(self, size, rng, vehicle):
        self.size, self.rng = size, float(rng)
        img = np.full((size, size, 3), (16, 18, 22), dtype=np.uint8)
        yy, xx = np.mgrid[0:size, 0:size]
        r = np.hypot(xx - size / 2, yy - size / 2) / (size / 2) * self.rng
        for ring in np.arange(10.0, self.rng + 0.1, 10.0):
            img[np.abs(r - ring) < self.rng / size * 0.8] = (48, 54, 62)
        img[size // 2, :] = (34, 38, 44)
        img[:, size // 2] = (34, 38, 44)
        # Ego footprint.
        ext = vehicle.bounding_box.extent
        hx, hy = self.px(ext.x, ext.y)
        lx, ly = self.px(-ext.x, -ext.y)
        img[min(hy, ly):max(hy, ly) + 1, [min(hx, lx), max(hx, lx)]] = (230, 232, 236)
        img[[min(hy, ly), max(hy, ly)], min(hx, lx):max(hx, lx) + 1] = (230, 232, 236)
        self.bg = img

    def px(self, x, y):
        s = self.size / 2
        return int(round(s + y / self.rng * s)), int(round(s - x / self.rng * s))

    def draw(self, x, y, colors, dot=1):
        img = self.bg.copy()
        s = self.size / 2
        u = np.round(s + y / self.rng * s).astype(np.int32)
        v = np.round(s - x / self.rng * s).astype(np.int32)
        for du in range(-(dot // 2), dot // 2 + 1):
            for dv in range(-(dot // 2), dot // 2 + 1):
                uu, vv = u + du, v + dv
                m = (uu >= 0) & (uu < self.size) & (vv >= 0) & (vv < self.size)
                img[vv[m], uu[m]] = colors[m]
        return img


_PIL_Image = None
_RADAR_WHITE = np.array([235, 235, 235], np.float32)
_RADAR_RED = np.array([255, 70, 60], np.float32)
_RADAR_BLUE = np.array([70, 140, 255], np.float32)


def _pil_image():
    global _PIL_Image
    if _PIL_Image is None:
        from PIL import Image  # only for a GUI that asks for JPEG
        _PIL_Image = Image
    return _PIL_Image


def encode_jpeg_bytes(rgb, quality=80):
    """RGB image (h x w x 3, uint8) -> raw JPEG bytes."""
    buf = io.BytesIO()
    _pil_image().fromarray(np.ascontiguousarray(rgb)).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def encode_jpeg(rgb, quality=80):
    """RGB image (h x w x 3, uint8) -> base64 JPEG."""
    return base64.b64encode(encode_jpeg_bytes(rgb, quality=quality)).decode("ascii")


class ViewStreamer:
    def __init__(self, emit, emit_binary=None):
        self.emit = emit
        self.emit_binary = emit_binary
        self.views = {}          # id -> {"actor", "spec", "period", "last", ...}
        self.lock = threading.Lock()
        self.jpeg = False        # frames as JPEG (the GUI's hello asked: remote_backend)
        self.binary = False      # raw binary frame wire format (opt-in via hello)
        self._pending = {}       # vid -> (v, rgb, frame_no) latest unencoded/unsent frame
        self._pend_lock = threading.Lock()
        self._pend_ev = threading.Event()
        self._enc_thread = None

    def _ensure_encoder(self):
        if self._enc_thread is not None and self._enc_thread.is_alive():
            return
        self._enc_thread = threading.Thread(target=self._encode_loop, daemon=True)
        self._enc_thread.start()

    def _encode_loop(self):
        while True:
            self._pend_ev.wait(0.2)
            self._pend_ev.clear()
            while True:
                with self._pend_lock:
                    if not self._pending:
                        break
                    vid, item = self._pending.popitem()
                v, rgb, frame_no = item
                if v.get("dead") or self.emit_binary is None:
                    continue
                try:
                    h, w = int(rgb.shape[0]), int(rgb.shape[1])
                    if self.jpeg:
                        payload = encode_jpeg_bytes(rgb)
                        is_jpeg = True
                    else:
                        payload = np.ascontiguousarray(rgb).tobytes()
                        is_jpeg = False
                    self.emit_binary(vid, w, h, int(frame_no), is_jpeg, payload)
                except Exception as e:
                    print("view %s binary emit failed: %s" % (vid, e), flush=True)

    def specs(self):
        return [dict(v["spec"]) for v in self.views.values()]

    def stop(self, notify=True):
        with self.lock:
            views, self.views = self.views, {}
        with self._pend_lock:
            self._pending.clear()
        for v in views.values():
            v["dead"] = True  # late callbacks of this actor are ignored
            try:
                v["actor"].stop()
                v["actor"].destroy()
            except RuntimeError:
                pass
        if views and notify:
            # The GUI must not keep showing the last frame of views that are gone.
            self.emit({"event": "views_active", "ids": []})

    def set(self, world, vehicle, specs):
        """Replace all views. spec: {id, kind, mode?, mount?, attrs?, width, height, fps}."""
        for spec in specs:  # validate everything before touching the world
            if spec.get("kind", "rgb") not in VIEW_KINDS:
                raise ValueError("不能作为视图显示的传感器类型：%s" % spec.get("kind"))
            if not spec.get("id"):
                raise ValueError("视图缺少 id")
        ids = [spec["id"] for spec in specs]
        if len(set(ids)) != len(ids):  # the second would replace the first and leak its sensor
            raise ValueError("视图 id 重复：%s" % ids)
        self.stop(notify=False)
        try:
            out = [self._add(world, vehicle, spec) for spec in specs]
        except Exception:
            self.stop(notify=False)  # no half-built set of views
            self.emit({"event": "views_active", "ids": []})  # the old ones are gone too
            raise
        self.emit({"event": "views_active", "ids": [o["id"] for o in out]})
        return out

    def _add(self, world, vehicle, spec):
        bl = world.get_blueprint_library()
        kind = spec.get("kind", "rgb")
        bp = bl.find(rigmod.SENSOR_BLUEPRINTS[kind])
        attrs = dict(rigmod.default_attrs(kind))
        attrs.update(spec.get("attrs") or {})
        w, h = int(spec.get("width", 640)), int(spec.get("height", 360))
        mount = spec.get("mount")
        if kind in CAMERA_KINDS:
            attrs["image_size_x"], attrs["image_size_y"] = w, h
            if not mount and "fov" not in (spec.get("attrs") or {}):
                attrs["fov"] = 60 if spec.get("mode") == "wheel" else 90
            tf = _transform(mount, vehicle) if mount else mode_mount(spec.get("mode", "chase"), vehicle)
        else:
            if kind == "lidar":
                attrs.setdefault("rotation_frequency", 10.0)
            tf = _transform(mount or default_mount(kind, vehicle), vehicle)
        for k, val in attrs.items():
            if bp.has_attribute(k):
                bp.set_attribute(k, str(val))
        v = {"spec": dict(spec), "kind": kind, "period": 1.0 / max(1.0, float(spec.get("fps", 12))),
             "last": 0.0, "mount": tf, "buf": [], "sweep": 0.0}
        if kind in ("lidar", "radar"):
            size = min(w, h)
            rng = float(attrs.get("range", 60.0))
            if kind == "lidar":
                rng = min(rng, 80.0)
                v["sweep"] = 1.0 / max(1.0, float(attrs.get("rotation_frequency", 10.0)))
            else:
                v["sweep"] = 0.1
            v["bev"] = _Bev(size, rng, vehicle)
        v["actor"] = actor = world.spawn_actor(bp, tf, attach_to=vehicle)
        vid = spec["id"]
        with self.lock:
            self.views[vid] = v
        # Bound to this view object, not its id: a late frame of a replaced
        # view must not be drawn with the new view's settings.
        actor.listen(lambda data, v=v, vid=vid: self._on_data(vid, v, data))
        return {"id": vid, "kind": kind, "actor": actor.id}

    # ------------------------------------------------------------ rendering
    def _on_data(self, vid, v, data):
        if v.get("dead"):
            return
        now = time.time()
        try:
            if v["kind"] in ("lidar", "radar"):
                # Collect one full sweep before drawing (the sensor returns a slice per tick).
                v["buf"].append((data.timestamp, self._points(v, data)))
                v["buf"] = [b for b in v["buf"] if data.timestamp - b[0] < v["sweep"] - 1e-6]
            if now - v["last"] < v["period"]:
                return
            v["last"] = now
            rgb = self._render(v, data)
            if self.binary and self.emit_binary is not None:
                # Copy camera slice so CARLA's buffer is free; drop stale frames before JPEG encoding.
                buf_rgb = np.ascontiguousarray(rgb)
                self._ensure_encoder()
                with self._pend_lock:
                    self._pending[vid] = (v, buf_rgb, data.frame)
                self._pend_ev.set()
                return
            jpeg = encode_jpeg(rgb) if self.jpeg else None
        except Exception as e:  # never kill the sensor thread
            print("view %s render failed: %s" % (vid, e), flush=True)
            return
        frame = {"event": "frame", "view": vid, "w": int(rgb.shape[1]), "h": int(rgb.shape[0]), "frame": data.frame}
        if jpeg is None:
            frame["rgb"] = base64.b64encode(np.ascontiguousarray(rgb).tobytes()).decode("ascii")
        else:
            frame["jpeg"] = jpeg
        self.emit(frame)

    def _points(self, v, data):
        """Points in the vehicle frame (x, y) with the colour value: height above
        the sensor (lidar) or radial velocity (radar). The full mount pose, so a
        pitched or rolled sensor lands where CARLA puts its points."""
        m = v["mount"]
        rot_t = v.get("_M_rot_T")
        if rot_t is None:
            M = np.asarray(m.get_matrix(), dtype=np.float32)  # sensor -> vehicle
            rot_t = np.ascontiguousarray(M[:3, :3].T)
            t_vec = M[:3, 3].copy()
            v["_M_rot_T"], v["_M_t"], v["_M_z"] = rot_t, t_vec, np.float32(m.location.z)
        else:
            t_vec = v["_M_t"]
        if v["kind"] == "lidar":
            p = np.frombuffer(data.raw_data, dtype=np.float32).reshape(-1, 4)
            xyz = p[:, :3]
            val = None
        else:
            d = np.frombuffer(data.raw_data, dtype=np.float32).reshape(-1, 4)  # velocity, azimuth, altitude, depth
            vel, az, alt, dep = d[:, 0], d[:, 1], d[:, 2], d[:, 3]
            ca = np.cos(alt)
            xyz = np.stack([dep * ca * np.cos(az), dep * ca * np.sin(az), dep * np.sin(alt)], 1)
            val = vel
        veh = xyz @ rot_t + t_vec
        if val is None:
            val = veh[:, 2] - v["_M_z"]  # colour by height relative to the sensor
        return np.stack([veh[:, 0], veh[:, 1], val], 1)

    def _render(self, v, data):
        kind = v["kind"]
        if kind in CAMERA_KINDS:
            if kind == "semantic":
                data.convert(carla.ColorConverter.CityScapesPalette)
            elif kind == "depth":
                data.convert(carla.ColorConverter.LogarithmicDepth)
            return np.frombuffer(data.raw_data, dtype=np.uint8).reshape(data.height, data.width, 4)[:, :, 2::-1]
        pts = np.concatenate([b[1] for b in v["buf"]]) if v["buf"] else np.zeros((0, 3), np.float32)
        if kind == "lidar":
            idx = np.clip((pts[:, 2] + np.float32(2.5)) * np.float32(255.0 / 4.0), 0, 255).astype(np.int32)
            return v["bev"].draw(pts[:, 0], pts[:, 1], _LUT[idx], dot=1)
        # Radar: velocity is relative to the sensor: red = closing in, blue = moving
        # away, white = same speed (a static object reads as closing while the ego drives).
        vel = pts[:, 2]
        t = np.clip(np.abs(vel) * np.float32(0.1), 0.0, 1.0)[:, None]
        tint = np.where(vel[:, None] < 0, _RADAR_RED, _RADAR_BLUE)
        cols = (_RADAR_WHITE * (np.float32(1.0) - t) + tint * t).astype(np.uint8)
        return v["bev"].draw(pts[:, 0], pts[:, 1], cols, dot=3)
