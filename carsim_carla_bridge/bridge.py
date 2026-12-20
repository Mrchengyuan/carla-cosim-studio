"""CarSim -> CARLA vehicle synchronisation.

CarSim is the single source of truth for vehicle dynamics. Every frame the
CarSim export vector is converted to CARLA conventions and pushed to the
CARLA vehicle: body pose, linear/angular velocity, per-wheel road steer angle
and per-wheel spin angle. With the modified CARLA (apply_external_state) this
is one atomic RPC per frame; on stock CARLA it falls back to set_transform +
per-wheel animation calls, which looks the same but reports zero velocity.
"""

import math
from dataclasses import dataclass, field

import numpy as np
import carla

import config as cfg
from coords import AnchorFrame, euler_from_rot, iso_to_carla_angular, iso_to_carla_vector

KMH_TO_MS = 1.0 / 3.6
RPM_TO_DEGS = 360.0 / 60.0

# CarSim wheel suffix -> CARLA wheel index (FL, FR, RL, RR)
WHEEL_SUFFIXES = ("L1", "R1", "L2", "R2")
CARLA_WHEELS = (
    carla.VehicleWheelLocation.FL_Wheel,
    carla.VehicleWheelLocation.FR_Wheel,
    carla.VehicleWheelLocation.BL_Wheel,
    carla.VehicleWheelLocation.BR_Wheel,
)


def front_axle_local(vehicle):
    """CarSim's default origin in the CARLA vehicle frame (m): front axle
    centreline, at ground level."""
    # Wheel positions come back in world cm; bring them to vehicle-local m.
    inv = np.array(vehicle.get_transform().get_inverse_matrix())
    wheels = vehicle.get_physics_control().wheels
    local = [inv @ np.array([w.position.x / 100.0, w.position.y / 100.0, w.position.z / 100.0, 1.0])
             for w in wheels[:2]]
    front_x = (local[0][0] + local[1][0]) / 2.0
    # Ground level from the bounding box bottom, which is pure geometry;
    # wheel heights depend on where the suspension happens to be.
    bb = vehicle.bounding_box
    return np.array([front_x, 0.0, bb.location.z - bb.extent.z])


def anchor_frame(world_map, a):
    """The CarSim global frame at CARLA transform a (a spawn point): on the
    road there, since spawn points sit 0.5-0.7 m above it."""
    z = a.location.z
    wp = world_map.get_waypoint(a.location)
    if wp is not None and abs(wp.transform.location.z - z) < 3.0:
        z = wp.transform.location.z
    return AnchorFrame((a.location.x, a.location.y, z), a.rotation.yaw, a.rotation.pitch, a.rotation.roll)


# Exports the pose needs; the others (speeds, wheel spin, jounce ...) are optional.
REQUIRED_EXPORTS = ("Xo", "Yo", "Zo", "Yaw", "Pitch", "Roll", "Steer_L1", "Steer_R1")


class CarSimExports:
    """Name-based access to the CarSim export vector, in SI + degrees."""

    def __init__(self, names, units=None):
        self.index = {n: i for i, n in enumerate(names)}
        units = self.units = units or cfg.UNITS
        self._angle = 1.0 if units["angle"] == "deg" else math.degrees(1.0)
        self._speed = KMH_TO_MS if units["speed"] == "km/h" else 1.0
        self._rate = 1.0 if units["rate"] == "deg/s" else math.degrees(1.0)
        self._spin = RPM_TO_DEGS if units["wheel_spin"] == "rpm" else math.degrees(1.0)
        self._jounce = 1e-3 if units.get("jounce", "mm") == "mm" else 1.0
        missing = [n for n in REQUIRED_EXPORTS if n not in self.index]
        if missing:
            raise ValueError("EXPORT_NAMES is missing required CarSim variables: %s" % missing)

    def has(self, name):
        return name in self.index

    def raw(self, obs, name, default=0.0):
        i = self.index.get(name)
        return float(obs[i]) if i is not None else default

    def angle(self, obs, name):          # -> deg
        return self.raw(obs, name) * self._angle

    def speed(self, obs, name):          # -> m/s
        return self.raw(obs, name) * self._speed

    def rate(self, obs, name):           # -> deg/s
        return self.raw(obs, name) * self._rate

    def spin(self, obs, name):           # -> deg/s
        return self.raw(obs, name) * self._spin

    def jounce(self, obs, name):         # -> m, + = compression
        return self.raw(obs, name) * self._jounce


class ExportCheck:
    """Plausibility of the CarSim exports. A list with the .sim's count but
    another order, or other units than the CarSim page says, raises no error:
    the pose, the algorithm and the records just get other variables. Warnings
    only, each once. Call it with the exports at the start (car at rest), then
    every frame from about 1 s on with the previous exports until done (the
    car moved, and the speeds were checked against the motion of Xo / Yo)."""

    MOVING = 2.0  # m/s

    def __init__(self, ex, wheel_radius=None, z0=0.0):
        """z0: the reference point's height above the ground (0 = front axle);
        None: Zo is not checked (height mode "ground": the car follows the
        CARLA road, and the CarSim road may lie at any height)."""
        self.ex, self.z0 = ex, None if z0 is None else float(z0)
        self.wheel_radius = list(wheel_radius or [0.33] * 4)
        self.done = False
        self._said = set()

    def __call__(self, obs, prev=None, dt=0.0):
        """New warnings (text, CarSim units); prev: the exports dt s earlier."""
        ex, w = self.ex, {}
        ua, us = ex.units.get("angle", "deg"), ex.units.get("speed", "km/h")
        if self.z0 is not None and abs(ex.raw(obs, "Zo") - self.z0) > 0.5:
            w["Zo"] = "Zo = %.3g m，平路上应约为参考点离地高度 %.2f m（CarSim 路面本来就在这个高度时，" \
                      "把高度模式改成“贴合 CARLA 路面”）" % (ex.raw(obs, "Zo"), self.z0)
        for n in ("Pitch", "Roll"):
            if abs(ex.angle(obs, n)) > 10.0:
                w[n] = "%s = %.4g %s（车身俯仰 / 侧倾一般不到 10°）" % (n, ex.raw(obs, n), ua)
        sl, sr = ex.angle(obs, "Steer_L1"), ex.angle(obs, "Steer_R1")
        big = max(abs(sl), abs(sr))  # below 1 deg: toe, not steering
        if big > 1.0 and (sl * sr <= 0.0 or min(abs(sl), abs(sr)) < 0.5 * big):
            w["Steer"] = "Steer_L1 = %.4g %s，Steer_R1 = %.4g %s（左右前轮转角应同号、大小相近）" % (
                ex.raw(obs, "Steer_L1"), ua, ex.raw(obs, "Steer_R1"), ua)
        if prev is not None and dt > 0:
            v = math.hypot(ex.raw(obs, "Xo") - ex.raw(prev, "Xo"), ex.raw(obs, "Yo") - ex.raw(prev, "Yo")) / dt
            if v >= self.MOVING:
                self.done = True
                moved = "%.4g %s" % (v / ex._speed, us)
                # Vx alone (body x): Vy in its place reads about 0.
                if ex.has("Vx") and not 0.7 * v < abs(ex.speed(obs, "Vx")) < 1.4 * v:
                    w["Vx"] = "Vx = %.4g %s，但 Xo / Yo 的变化折合 %s" % (ex.raw(obs, "Vx"), us, moved)
                # Wheel by wheel (slip stays well inside the band this early).
                bad = [(s, abs(math.radians(ex.spin(obs, "AVy_" + s))) * r)
                       for s, r in zip(WHEEL_SUFFIXES, self.wheel_radius) if ex.has("AVy_" + s)]
                bad = [(s, vw) for s, vw in bad if not 0.6 * v < vw < 1.6 * v]
                if bad:
                    w["AVy"] = "车轮转速 %s（%s）按 CARLA 车的车轮半径折合 %s %s，但 Xo / Yo 的变化折合 %s" % (
                        "、".join("AVy_" + s for s, _ in bad), ex.units.get("wheel_spin", "rpm"),
                        "、".join("%.4g" % (vw / ex._speed) for _, vw in bad), us, moved)
        new = [t for k, t in w.items() if k not in self._said]
        self._said.update(w)
        return ["导出变量可疑：%s。“CarSim 动力学”页的导出变量顺序或单位可能与 .sim 不一致" % t for t in new]


@dataclass
class SyncedState:
    transform: carla.Transform
    velocity: carla.Vector3D
    angular_velocity: carla.Vector3D
    wheel_steer: list = field(default_factory=list)
    wheel_rotation: list = field(default_factory=list)
    wheel_suspension: list = field(default_factory=list)
    throttle: float = 0.0
    steer: float = 0.0
    brake: float = 0.0
    gear: int = 0


class CarlaVehicleSync:
    """Drives one CARLA vehicle from CarSim exports."""

    def __init__(self, world, vehicle, anchor, export_names=None, use_external_api=None, settings=None):
        """settings: namespace with config.py attribute names (see
        settings.to_bridge_cfg); defaults to config.py itself."""
        self.cfg = settings or cfg
        self.world = world
        self.vehicle = vehicle
        self._map = world.get_map()
        self.ex = CarSimExports(export_names or self.cfg.EXPORT_NAMES, self.cfg.UNITS)
        # CarSim's origin is on the ground (Zo = 0 on flat road); CARLA spawn
        # points sit 0.5-0.7 m above the road so cars can drop onto it. Anchor
        # the CarSim ground on the road there, or the car floats all run long.
        self.anchor = anchor_frame(self._map, anchor)
        self.ref_local = self._reference_point_local()
        self.wheel_radius_m = self._wheel_radii()
        self.wheel_angle = [0.0] * 4
        self._prev = None  # (time, position, R) for finite differences
        ex = self.ex
        self._has_steer = tuple(ex.has("Steer_" + s) for s in WHEEL_SUFFIXES)
        self._has_avy = tuple(ex.has("AVy_" + s) for s in WHEEL_SUFFIXES)
        self._has_jnc = all(ex.has("Jnc_" + s) for s in WHEEL_SUFFIXES)
        self._has_vxvy = ex.has("Vx") and ex.has("Vy")
        self._has_av = ex.has("AVx") and ex.has("AVy") and ex.has("AVz")
        self._has_gear = ex.has("GearStat")
        self._has_throttle = ex.has("Throttle")
        self._has_steer_sw = ex.has("Steer_SW")
        self._last_steer_sent = [0.0] * 4
        try:
            self._no_render = bool(world.get_settings().no_rendering_mode)
        except Exception:
            self._no_render = False

        auto = use_external_api is None
        self.external_api = hasattr(vehicle, "apply_external_state") if auto else bool(use_external_api)
        self.server_api = None  # does the server have the API: True / False / not tried
        if self.external_api:
            try:
                vehicle.enable_external_dynamics()
                self.server_api = True
            except RuntimeError as e:
                # A patched client talks to an original server: the call is unknown there.
                if not auto:
                    raise RuntimeError("这个 CARLA 服务器不是改版，不支持外部动力学接口；"
                                       "请把“CARLA 接口”设为“自动”或“强制原版兼容”（%s）" % e)
                self.external_api, self.server_api = False, False
        if not self.external_api:
            vehicle.set_simulate_physics(False)

    # ------------------------------------------------------------------ setup
    def _reference_point_local(self):
        ref = self.cfg.CARSIM_REFERENCE_POINT
        if ref != "front_axle":
            return np.asarray(ref, dtype=float)
        return front_axle_local(self.vehicle)

    def _wheel_radii(self):
        return [w.radius / 100.0 for w in self.vehicle.get_physics_control().wheels[:4]]

    # ------------------------------------------------------------------ core
    def compute(self, obs, sim_time, dt):
        ex = self.ex
        p_iso = (ex.raw(obs, "Xo"), ex.raw(obs, "Yo"), ex.raw(obs, "Zo"))
        ref_world, R = self.anchor.pose_to_world(
            p_iso, ex.angle(obs, "Yaw"), ex.angle(obs, "Pitch"), ex.angle(obs, "Roll"))
        # CarSim reports the reference point; CARLA wants the actor origin.
        actor_pos = ref_world - R @ self.ref_local
        yaw, pitch, roll = euler_from_rot(R)

        if self.cfg.Z_MODE == "ground":
            # Road height from the OpenDRIVE map. A raycast would hit our own
            # car body, so do not use world.ground_projection() here.
            wp = self._map.get_waypoint(
                carla.Location(float(ref_world[0]), float(ref_world[1]), float(ref_world[2])))
            if wp is not None:
                # Put the CarSim reference point (ground level) on the road.
                actor_pos[2] = wp.transform.location.z - R[2] @ self.ref_local

        velocity, angular = self._velocities(obs, R, actor_pos, sim_time)

        # Road-wheel steer: CarSim + = left, CARLA + = right.
        steer = [-ex.angle(obs, "Steer_" + s) if h else 0.0 for s, h in zip(WHEEL_SUFFIXES, self._has_steer)]

        # Wheel spin: integrate CarSim wheel speed (keeps slip visible);
        # fall back to rolling without slip.
        v_fwd = float(np.dot(velocity, R[:, 0]))
        spin_sign_dt = self.cfg.WHEEL_SPIN_SIGN * dt
        for i, (s, has_avy) in enumerate(zip(WHEEL_SUFFIXES, self._has_avy)):
            if has_avy:
                w_degs = ex.spin(obs, "AVy_" + s)
            else:
                w_degs = math.degrees(v_fwd / self.wheel_radius_m[i])
            self.wheel_angle[i] = (self.wheel_angle[i] + spin_sign_dt * w_degs) % 360.0

        # Suspension travel: same sign as CarSim jounce and PhysX suspJounce
        # (+ = compression, wheel moves up towards the body).
        suspension = [ex.jounce(obs, "Jnc_" + s) for s in WHEEL_SUFFIXES] if self._has_jnc else []

        gear = int(round(ex.raw(obs, "GearStat"))) if self._has_gear else 0
        return SyncedState(
            transform=carla.Transform(
                carla.Location(float(actor_pos[0]), float(actor_pos[1]), float(actor_pos[2])),
                carla.Rotation(pitch=pitch, yaw=yaw, roll=roll)),
            velocity=carla.Vector3D(float(velocity[0]), float(velocity[1]), float(velocity[2])),
            angular_velocity=carla.Vector3D(float(angular[0]), float(angular[1]), float(angular[2])),
            wheel_steer=steer,
            wheel_rotation=list(self.wheel_angle),
            wheel_suspension=suspension,
            throttle=ex.raw(obs, "Throttle") if self._has_throttle else 0.0,
            steer=max(-1.0, min(1.0, -ex.angle(obs, "Steer_SW") / self.cfg.STEERING_WHEEL_MAX_DEG))
            if self._has_steer_sw else 0.0,
            gear=gear,
        )

    def _velocities(self, obs, R, actor_pos, t):
        ex = self.ex
        if self._has_vxvy:
            # CarSim Vx/Vy are body-frame; vertical speed is small, use 0.
            v_body = iso_to_carla_vector((ex.speed(obs, "Vx"), ex.speed(obs, "Vy"), 0.0))
            velocity = R @ v_body
        elif self._prev is not None and t > self._prev[0]:
            velocity = (actor_pos - self._prev[1]) / (t - self._prev[0])
        else:
            velocity = np.zeros(3)

        if self._has_av:
            w_body = iso_to_carla_angular((ex.rate(obs, "AVx"), ex.rate(obs, "AVy"), ex.rate(obs, "AVz")))
            angular = R @ w_body
        elif self._prev is not None and t > self._prev[0]:
            # Small-angle rotation vector from R_prev -> R, Unreal components.
            dR = R @ self._prev[2].T
            rotvec = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / 2.0
            angular = np.degrees(rotvec) / (t - self._prev[0])
        else:
            angular = np.zeros(3)

        self._prev = (t, actor_pos.copy(), R.copy())
        return velocity, angular

    def apply(self, state):
        v = self.vehicle
        if self.external_api:
            v.apply_external_state(
                state.transform, state.velocity, state.angular_velocity,
                state.wheel_steer, state.wheel_rotation, state.wheel_suspension,
                state.throttle, state.steer, state.brake, state.gear)
            return
        # Stock CARLA fallback: same visuals except suspension travel (no
        # Python API for wheel height), and get_velocity()/IMU read zero.
        v.set_transform(state.transform)
        if self._no_render:
            return
        for i, (loc, ang) in enumerate(zip(CARLA_WHEELS, state.wheel_steer)):
            if i < 2 or ang != 0.0 or self._last_steer_sent[i] != 0.0:
                v.set_wheel_steer_direction(loc, ang)
                self._last_steer_sent[i] = ang
        for loc, ang in zip(CARLA_WHEELS, state.wheel_rotation):
            v.set_wheel_pitch_angle(loc, ang)

    def sync(self, obs, sim_time, dt):
        state = self.compute(obs, sim_time, dt)
        self.apply(state)
        return state

    def release(self):
        """Hand the vehicle back to CARLA's own physics."""
        if self.external_api:
            self.vehicle.restore_physx_physics()
        else:
            self.vehicle.set_simulate_physics(True)
