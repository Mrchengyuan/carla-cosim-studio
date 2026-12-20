"""Stand-in for CarSimEnv when no CarSim license is available (e.g. on Linux).

Same interface as python_carsim_env.carsim_env.CarSimEnv and produces the
same export variables, in CarSim conventions (ISO axes) and in the units set
on the CarSim page (carsim.units; default deg, km/h, deg/s, rpm, mm), so the
bridge can be exercised end to end. The dynamics are a kinematic bicycle
with Ackermann steering and quasi-static roll/pitch - enough to check signs,
not a vehicle model. Like CarSim, it reports the front axle (CarSim's default
reference point): Xo / Yo / Vy are the front axle's, which in a turn swings
out of the rear axle's path.
"""

import math


class MockCarSimEnv:
    WHEELBASE = 2.9      # m
    TRACK = 1.6          # m
    WHEEL_RADIUS = 0.35  # m
    STEER_RATIO = 16.0   # steering wheel deg / road wheel deg

    def __init__(self, export_names, t_step=0.001, t_stop=60.0, units=None, init_speed=0.0):
        self.export_names = list(export_names)
        self.init_speed = float(init_speed)  # m/s at t = 0 (like a .sim's initial speed)
        self.config = {"t_start": 0.0, "t_stop": t_stop, "t_step": t_step,
                       "n_import": 3, "n_export": len(self.export_names)}
        self.t_step = t_step
        self.t_stop = t_stop
        # User units -> the units set on the CarSim page (as bridge.CarSimExports reads them).
        u = units or {}
        k = {"angle": 1.0 if u.get("angle", "deg") == "deg" else math.radians(1.0),
             "speed": 1.0 if u.get("speed", "km/h") == "km/h" else 1.0 / 3.6,
             "rate": 1.0 if u.get("rate", "deg/s") == "deg/s" else math.radians(1.0),
             "wheel_spin": 1.0 if u.get("wheel_spin", "rpm") == "rpm" else 2 * math.pi / 60.0,
             "jounce": 1.0 if u.get("jounce", "mm") == "mm" else 1e-3}
        kind = {"Yaw": "angle", "Pitch": "angle", "Roll": "angle", "Steer_SW": "angle",
                "Vx": "speed", "Vy": "speed", "AVx": "rate", "AVy": "rate", "AVz": "rate"}
        for s in ("L1", "R1", "L2", "R2"):
            kind.update({"Steer_" + s: "angle", "AVy_" + s: "wheel_spin", "Jnc_" + s: "jounce"})
        self._unit = {n: k[g] for n, g in kind.items()}

    def reset(self):
        self.t_current = 0.0
        self.x = self.y = self.psi = 0.0
        self.v = self.init_speed
        self.ax = self.ay = 0.0
        self.roll = self.pitch = 0.0
        self.prev_roll = self.prev_pitch = 0.0
        self.delta_l = self.delta_r = 0.0
        self.steer_sw = self.throttle = 0.0
        self.done = False
        return self._exports()

    def control_step(self, action, inner_steps):
        throttle, brake, steer_sw = (list(action) + [0.0, 0.0, 0.0])[:3]
        self.throttle, self.steer_sw = throttle, steer_sw
        delta = math.radians(steer_sw / self.STEER_RATIO)  # + = left (ISO)
        tan_d = math.tan(delta)
        inv_wb = 1.0 / self.WHEELBASE
        a_base = 3.0 * throttle - 8.0 * brake
        dt = self.t_step
        v, x, y, psi = self.v, self.x, self.y, self.psi
        ax, ay = self.ax, self.ay
        roll, pitch = self.roll, self.pitch
        prev_roll, prev_pitch = self.prev_roll, self.prev_pitch
        cos, sin = math.cos, math.sin
        for _ in range(inner_steps):
            a = a_base - 0.02 * v
            if v <= 0.0 and a < 0.0:
                a = 0.0
            v = v + a * dt
            if v < 0.0:
                v = 0.0
            r = v * tan_d * inv_wb
            c, s = cos(psi), sin(psi)
            # Front axle: the rear axle's velocity (v along the body) plus yaw rate x wheelbase.
            x += v * (c - tan_d * s) * dt
            y += v * (s + tan_d * c) * dt
            psi += r * dt
            ax, ay = a, v * r
            prev_roll, prev_pitch = roll, pitch
            roll = 0.6 * ay      # deg; left turn -> body rolls right (+)
            pitch = -0.4 * ax    # deg; braking -> nose down (+)
        self.v, self.x, self.y, self.psi = v, x, y, psi
        self.ax, self.ay = ax, ay
        self.roll, self.pitch = roll, pitch
        self.prev_roll, self.prev_pitch = prev_roll, prev_pitch
        self.t_current += dt * inner_steps
        # Ackermann: inner wheel steers more.
        if abs(delta) > 1e-6:
            R = self.WHEELBASE / abs(tan_d)
            inner = math.atan(self.WHEELBASE / (R - self.TRACK / 2))
            outer = math.atan(self.WHEELBASE / (R + self.TRACK / 2))
            s = math.copysign(1.0, delta)
            self.delta_l, self.delta_r = (s * inner, s * outer) if delta > 0 else (s * outer, s * inner)
        else:
            self.delta_l = self.delta_r = 0.0
        self.done = self.t_current >= self.t_stop
        return self._exports(), 0.0, self.done, {"return_code": 0}

    def close(self):
        self.done = True

    def _exports(self):
        spin_rpm = self.v / self.WHEEL_RADIUS * 60.0 / (2 * math.pi)
        tan_d = math.tan(math.radians(self.steer_sw / self.STEER_RATIO))
        yaw_rate = self.v * tan_d / self.WHEELBASE
        vals = {
            "Xo": self.x, "Yo": self.y, "Zo": 0.0,
            "Yaw": math.degrees(self.psi), "Pitch": self.pitch, "Roll": self.roll,
            "Vx": self.v * 3.6, "Vy": self.v * tan_d * 3.6,
            "AVx": 0.0, "AVy": 0.0, "AVz": math.degrees(yaw_rate),
            "Steer_SW": self.steer_sw,
            "Steer_L1": math.degrees(self.delta_l), "Steer_R1": math.degrees(self.delta_r),
            "Steer_L2": 0.0, "Steer_R2": 0.0,
            "AVy_L1": spin_rpm, "AVy_R1": spin_rpm, "AVy_L2": spin_rpm, "AVy_R2": spin_rpm,
            "Throttle": self.throttle, "GearStat": 1.0 if self.v > 0 else 0.0,
            # Quasi-static jounce, mm: outer wheels compress in a turn
            # (left turn: ay > 0, right side is outer), front compresses on braking.
            "Jnc_L1": -4.0 * self.ay - 3.0 * self.ax, "Jnc_R1": 4.0 * self.ay - 3.0 * self.ax,
            "Jnc_L2": -4.0 * self.ay + 3.0 * self.ax, "Jnc_R2": 4.0 * self.ay + 3.0 * self.ax,
        }
        return tuple(float(vals.get(n, 0.0)) * self._unit.get(n, 1.0) for n in self.export_names)
