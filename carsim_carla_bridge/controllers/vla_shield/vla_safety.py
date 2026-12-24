"""Fast-System (20-50 Hz) Trajectory Tracker & Physical Safety Shield.

Enforces hard physical and safety constraints over Slow-System VLA proposals:
    1. Longitudinal TTC / RSS Control Barrier Function (CBF) against lead
       vehicles, static construction cones/barriers, pedestrians & red lights.
    2. Lateral Road-Boundary & Obstacle-Clearance CBF via multi-horizon
       kinematic-dynamic bicycle rollout (prevents hallucinated off-road swerves
       or side-swipes into adjacent obstacles).
    3. Dynamic Kamm Tire Friction Circle (sqrt(ax^2 + ay^2) <= eta * mu * g)
       accounting for vehicle understeer gradient K_us.
    4. Steering-rate, acceleration-jerk, and Slow-System staleness watchdog.
"""

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from vla_types import SE2Pose, ShieldResult, VLAObservation, VLAPlan, transform_waypoints_se2, wrap_angle


G_ACC = 9.81


class PhysicalSafetyShield:
    """Hard-constrained CBF + Friction-Circle safety filter for VLA outputs."""

    def __init__(
        self,
        wheelbase: float = 2.76,
        understeer_grad: float = 0.0018,  # s^2/m^2
        ego_length: float = 4.70,
        ego_width: float = 2.00,
        mu: float = 0.85,
        friction_use: float = 0.82,
        ax_min: float = -7.5,
        ax_max: float = 2.8,
        delta_max: float = 0.38,          # rad
        delta_rate_max: float = 0.65,     # rad/s
        cbf_alpha_lon: float = 1.2,
        reaction_t: float = 0.30,
        min_gap_m: float = 3.2,
        side_margin_m: float = 0.45,
        lane_margin_m: float = 0.25,
        stale_timeout_s: float = 1.5,
    ):
        self.L = float(wheelbase)
        self.K_us = float(understeer_grad)
        self.ego_length = float(ego_length)
        self.ego_width = float(ego_width)
        self.mu = max(0.15, float(mu))
        self.friction_use = max(0.3, min(0.98, float(friction_use)))
        self.ax_min = float(ax_min)
        self.ax_max = float(ax_max)
        self.delta_max = float(delta_max)
        self.delta_rate_max = float(delta_rate_max)
        self.cbf_alpha_lon = float(cbf_alpha_lon)
        self.reaction_t = float(reaction_t)
        self.min_gap_m = float(min_gap_m)
        self.side_margin_m = float(side_margin_m)
        self.lane_margin_m = float(lane_margin_m)
        self.stale_timeout_s = max(0.3, float(stale_timeout_s))
        self._prev_delta = 0.0
        self._prev_ax = 0.0

    def reset(self) -> None:
        self._prev_delta = 0.0
        self._prev_ax = 0.0

    def lateral_accel(self, v_ms: float, delta: float) -> float:
        """Steady-state dynamic bicycle lateral acceleration a_y(v, delta)."""
        denom = self.L * (1.0 + self.K_us * v_ms * v_ms)
        return (v_ms * v_ms / max(0.5, denom)) * math.tan(max(-0.6, min(0.6, delta)))

    def road_lateral_bounds(self, obs: VLAObservation) -> Tuple[float, float]:
        """Compute drivable ego-frame [y_right_min, y_left_max] bounds in meters.

        In CarSim ego frame, y > 0 is left; lane_offset > 0 means ego is left of
        current lane center, so current lane center sits at y_c = -lane_offset.
        """
        lw = max(2.8, obs.lane_width)
        half_ego = 0.5 * self.ego_width + self.lane_margin_m
        y_center = -obs.lane_offset
        y_left = y_center + (1.5 * lw if obs.has_left_lane else 0.5 * lw) - half_ego
        y_right = y_center - (1.5 * lw if obs.has_right_lane else 0.5 * lw) + half_ego
        if y_right > y_left:
            mid = 0.5 * (y_left + y_right)
            return mid - 0.15, mid + 0.15
        return y_right, y_left

    def _rollout_clearance(
        self,
        delta: float,
        v_ms: float,
        ax: float,
        obs: VLAObservation,
        y_right: float,
        y_left: float,
        horizon_s: float = 1.4,
        n_steps: int = 7,
    ) -> Tuple[float, float]:
        """Evaluate worst-case (boundary_margin_m, obstacle_margin_m) over short rollout."""
        dt = horizon_s / n_steps
        x, y, psi, v = 0.0, 0.0, obs.heading_err_rad, max(0.0, v_ms)
        min_bnd = 10.0
        min_obs = 10.0
        half_w = 0.5 * self.ego_width + self.side_margin_m
        half_l = 0.5 * self.ego_length + 0.6

        # Pre-filter relevant nearby objects once
        near = []
        for o in obs.objects:
            rx = float(o.get("rel_x", 0.0))
            ry = float(o.get("rel_y", 0.0))
            if -6.0 <= rx <= max(20.0, v_ms * horizon_s + 14.0) and abs(ry) <= 9.0:
                ol = max(0.8, float(o.get("length", 4.5 if o.get("type") == "vehicle" else 0.8)))
                ow = max(0.6, float(o.get("width", 2.0 if o.get("type") == "vehicle" else 0.8)))
                # rel_vx is relative to ego; convert obstacle absolute speed approx
                rvx_ms = float(o.get("rel_vx", 0.0)) / 3.6
                rvy_ms = float(o.get("rel_vy", 0.0)) / 3.6
                near.append((rx, ry, rvx_ms + v_ms, rvy_ms, 0.5 * ol, 0.5 * ow))

        for k in range(1, n_steps + 1):
            t_k = k * dt
            beta = math.atan(0.5 * math.tan(delta))
            yaw_rate = (v / self.L) * math.tan(delta) / (1.0 + self.K_us * v * v)
            x += v * math.cos(psi + beta) * dt
            y += v * math.sin(psi + beta) * dt
            psi = wrap_angle(psi + yaw_rate * dt)
            v = max(0.0, v + ax * dt)

            # Lane curvature offset along x if center_rel exists
            lane_y = -obs.lane_offset
            if obs.center_rel:
                best = min(obs.center_rel, key=lambda p: abs(p[0] - x))
                lane_y = best[1]
            cur_left = lane_y + (y_left - (-obs.lane_offset))
            cur_right = lane_y + (y_right - (-obs.lane_offset))
            min_bnd = min(min_bnd, cur_left - y, y - cur_right)

            for ox0, oy0, ovx, ovy, ohl, ohw in near:
                ox = ox0 + ovx * t_k
                oy = oy0 + ovy * t_k
                dx = abs(ox - x) - (half_l + ohl)
                dy = abs(oy - y) - (half_w + ohw)
                if dx < 0.0 and dy < 0.0:
                    sep = -min(-dx, -dy)
                else:
                    sep = math.hypot(max(0.0, dx), max(0.0, dy))
                min_obs = min(min_obs, sep)
        return min_bnd, min_obs

    def filter(
        self,
        ax_nom: float,
        delta_nom: float,
        obs: VLAObservation,
        dt: float,
        plan_age_s: float = 0.0,
        shield_enabled: bool = True,
    ) -> ShieldResult:
        """Project nominal [ax_nom, delta_nom] onto the physically safe set."""
        dt = max(1e-3, float(dt))
        v = max(0.0, obs.speed_ms)
        ax_nom = max(self.ax_min, min(self.ax_max, float(ax_nom)))
        delta_nom = max(-self.delta_max, min(self.delta_max, float(delta_nom)))

        # Compute baseline diagnostic metrics even if shield is disabled (for A/B ablation)
        a_max_total = self.friction_use * self.mu * G_ACC
        y_right, y_left = self.road_lateral_bounds(obs)

        # 1. Longitudinal CBF (lead vehicles, cones, pedestrians, red lights)
        ax_cap_lon = self.ax_max
        min_h_lon = 25.0
        min_ttc = 99.0
        lon_reason = ""

        a_comfort_brake = min(5.5, 0.72 * self.mu * G_ACC)
        half_ego_w = 0.5 * self.ego_width + 0.30
        for o in obs.objects:
            rx = float(o.get("rel_x", 0.0))
            ry = float(o.get("rel_y", 0.0))
            if rx <= 0.2:
                continue
            ow = float(o.get("width", 1.9 if o.get("type") == "vehicle" else 0.7))
            if abs(ry) > half_ego_w + 0.5 * ow:
                continue
            gap = max(0.0, float(o.get("gap", rx - 0.5 * self.ego_length - 1.5)))
            rel_vx_ms = float(o.get("rel_vx", -v * 3.6)) / 3.6  # negative = closing
            closing_v = max(0.0, -rel_vx_ms)
            v_obj = max(0.0, v + rel_vx_ms)
            if closing_v > 0.2:
                min_ttc = min(min_ttc, gap / closing_v)

            # Barrier function h_lon = gap - d_min - tau*v - max(0, v^2 - v_obj^2)/(2*a_safe)
            d_stop = max(0.0, v * v - v_obj * v_obj) / max(1.0, 2.0 * a_comfort_brake)
            h_lon = gap - self.min_gap_m - self.reaction_t * v - d_stop
            min_h_lon = min(min_h_lon, h_lon)

            # Enforce h_dot + alpha * h >= 0 -> upper bound on ax
            # Approximate dh/dt ~= rel_vx - (tau + v/a_safe)*ax
            denom = self.reaction_t + v / max(1.0, a_comfort_brake)
            ax_allow = (rel_vx_ms + self.cbf_alpha_lon * h_lon) / max(0.15, denom)
            if h_lon < 0.0:
                # Emergency RSS braking floor when inside barrier
                ax_allow = min(ax_allow, -min(6.5, 0.85 * self.mu * G_ACC))
            if ax_allow < ax_cap_lon:
                ax_cap_lon = max(self.ax_min, ax_allow)
                otype = str(o.get("type", "vehicle"))
                lon_reason = "行人避险CBF" if otype == "walker" else ("静态障碍CBF" if otype == "static" else "纵向防撞CBF")

        # Traffic light longitudinal barrier
        if obs.light_state in ("red", "yellow") and obs.light_dist is not None and 0.5 < obs.light_dist < 50.0:
            stop_d = max(0.0, obs.light_dist - 2.2)
            h_light = stop_d - (v * v) / max(1.0, 2.0 * a_comfort_brake)
            min_h_lon = min(min_h_lon, h_light)
            if h_light < 2.0:
                ax_light = max(self.ax_min, (-v + self.cbf_alpha_lon * h_light) / max(0.3, v / a_comfort_brake + 0.25))
                if ax_light < ax_cap_lon:
                    ax_cap_lon = ax_light
                    lon_reason = "红灯停车CBF"

        if not shield_enabled:
            ay_nom = self.lateral_accel(v, delta_nom)
            fric_r = math.hypot(ax_nom, ay_nom) / max(0.5, self.mu * G_ACC)
            bnd_m, obs_m = self._rollout_clearance(delta_nom, v, ax_nom, obs, y_right, y_left)
            self._prev_ax, self._prev_delta = ax_nom, delta_nom
            return ShieldResult(
                ax_nom=ax_nom, delta_nom=delta_nom, ax_safe=ax_nom, delta_safe=delta_nom,
                active=False, reasons=[], cbf_margin=min(min_h_lon, bnd_m, obs_m),
                friction_ratio=fric_r, min_ttc=min_ttc, lon_cap_ax=ax_cap_lon,
                safe_speed_kmh=max(0.0, (v + ax_nom * dt) * 3.6),
            )

        reasons: List[str] = []
        ax_safe = ax_nom
        delta_safe = delta_nom

        # 0. Slow-System Staleness Watchdog (graceful MRM slowdown if VLM stalls)
        if plan_age_s > self.stale_timeout_s:
            ax_stale = min(ax_safe, -1.8 if v > 6.0 else -0.8)
            if ax_stale < ax_safe - 0.05:
                ax_safe = ax_stale
                reasons.append("VLA超时降级")

        # 1. Apply Longitudinal CBF cap
        if ax_safe > ax_cap_lon + 0.08:
            ax_safe = ax_cap_lon
            if lon_reason and lon_reason not in reasons:
                reasons.append(lon_reason)

        # 2. Lateral Road-Boundary & Obstacle-Clearance CBF search
        # Check nominal steering first; if unsafe, project to closest safe steering angle
        bnd_nom, obs_nom = self._rollout_clearance(delta_safe, v, ax_safe, obs, y_right, y_left)
        min_lat_margin = min(bnd_nom, obs_nom)
        lat_lo, lat_hi = -self.delta_max, self.delta_max

        if bnd_nom < 0.0 or obs_nom < 0.0:
            # Evaluate a dense candidate grid around delta_safe to find minimal-deviation safe steering
            best_d = delta_safe
            best_cost = 1e18
            best_safe_margin = min_lat_margin
            n_grid = 25
            for i in range(n_grid):
                cand = -self.delta_max + (2.0 * self.delta_max) * (i / (n_grid - 1))
                # Respect single-step rate reachability with slight safety margin
                if abs(cand - self._prev_delta) > self.delta_rate_max * dt * 2.5 + 0.06:
                    continue
                bm, om = self._rollout_clearance(cand, v, ax_safe, obs, y_right, y_left)
                m = min(bm, om)
                if m >= 0.0:
                    cost = abs(cand - delta_nom) + 0.05 * abs(cand)
                else:
                    cost = 100.0 - 50.0 * m + abs(cand - delta_nom)
                if cost < best_cost:
                    best_cost = cost
                    best_d = cand
                    best_safe_margin = m
            if abs(best_d - delta_safe) > 0.005:
                delta_safe = best_d
                min_lat_margin = best_safe_margin
                if bnd_nom < 0.0:
                    reasons.append("车道边界CBF")
                if obs_nom < 0.0:
                    reasons.append("横向避障CBF")
                # If even best steering cannot clear obstacle, also engage emergency braking
                if best_safe_margin < 0.0 and ax_safe > -4.5:
                    ax_safe = max(self.ax_min, min(ax_safe, -min(6.0, 0.8 * self.mu * G_ACC)))
                    if "横向避障CBF" not in reasons:
                        reasons.append("横向避障CBF")

        # 3. Dynamic Kamm Tire Friction Circle: sqrt(ax^2 + ay^2) <= eta * mu * g
        ay_safe = self.lateral_accel(v, delta_safe)
        total_a = math.hypot(ax_safe, ay_safe)
        if total_a > a_max_total and total_a > 1e-6:
            reasons.append("摩擦圆约束")
            # Preserve emergency braking priority if ax_safe < -3.0; else cap ay first then scale ax
            if ax_safe < -3.0:
                ax_lim = max(-a_max_total * 0.96, ax_safe)
                ay_budget = math.sqrt(max(0.0, a_max_total * a_max_total - ax_lim * ax_lim))
                if abs(ay_safe) > ay_budget and v > 1.0:
                    denom = self.L * (1.0 + self.K_us * v * v)
                    tan_max = ay_budget * denom / (v * v)
                    d_cap = math.atan(max(0.0, tan_max))
                    delta_safe = max(-d_cap, min(d_cap, delta_safe))
                ax_safe = ax_lim
            else:
                # Cap lateral accel to 88% of friction circle, leave remaining budget for longitudinal
                ay_cap = a_max_total * 0.88
                if abs(ay_safe) > ay_cap and v > 1.0:
                    denom = self.L * (1.0 + self.K_us * v * v)
                    d_cap = math.atan(max(0.0, ay_cap * denom / (v * v)))
                    delta_safe = max(-d_cap, min(d_cap, delta_safe))
                    ay_safe = self.lateral_accel(v, delta_safe)
                ax_budget = math.sqrt(max(0.0, a_max_total * a_max_total - ay_safe * ay_safe))
                ax_safe = max(-ax_budget, min(ax_budget, ax_safe))

        # 4. Steering rate & standstill protection
        max_dstep = self.delta_rate_max * dt
        delta_clamped = max(self._prev_delta - max_dstep, min(self._prev_delta + max_dstep, delta_safe))
        if abs(delta_clamped - delta_safe) > 0.015:
            delta_safe = delta_clamped
            if "转向速率限幅" not in reasons:
                reasons.append("转向速率限幅")
        if v < 0.35 and ax_safe < 0.0:
            ax_safe = max(-2.5 * v, ax_safe)
            delta_safe = self._prev_delta if v < 0.15 else delta_safe

        ax_safe = max(self.ax_min, min(self.ax_max, ax_safe))
        delta_safe = max(-self.delta_max, min(self.delta_max, delta_safe))
        ay_final = self.lateral_accel(v, delta_safe)
        fric_ratio = math.hypot(ax_safe, ay_final) / max(0.5, self.mu * G_ACC)
        active = bool(reasons) or abs(ax_safe - ax_nom) > 0.15 or abs(math.degrees(delta_safe - delta_nom)) > 0.4

        self._prev_ax, self._prev_delta = ax_safe, delta_safe
        return ShieldResult(
            ax_nom=ax_nom,
            delta_nom=delta_nom,
            ax_safe=ax_safe,
            delta_safe=delta_safe,
            active=active,
            reasons=reasons,
            cbf_margin=min(min_h_lon, min_lat_margin),
            friction_ratio=fric_ratio,
            min_ttc=min_ttc,
            lon_cap_ax=ax_cap_lon,
            lat_bounds_delta=(lat_lo, lat_hi),
            safe_speed_kmh=max(0.0, (v + ax_safe * dt) * 3.6),
        )


class FastTrajectoryTracker:
    """20-50 Hz latency-compensated waypoint tracker + CarSim / ax_delta adapter."""

    def __init__(
        self,
        wheelbase: float = 2.76,
        lookahead_min: float = 7.0,
        lookahead_gain: float = 0.45,
        speed_kp: float = 0.75,
        steer_ratio_init: float = 19.0,
        brake_max_mpa: float = 8.0,
    ):
        self.L = float(wheelbase)
        self.lookahead_min = float(lookahead_min)
        self.lookahead_gain = float(lookahead_gain)
        self.speed_kp = float(speed_kp)
        self.steer_ratio = float(steer_ratio_init)
        self.brake_max_mpa = float(brake_max_mpa)
        self._v_err_int = 0.0

    def reset(self) -> None:
        self._v_err_int = 0.0

    def compute_nominal(
        self,
        plan: Optional[VLAPlan],
        obs: VLAObservation,
        default_kmh: float = 60.0,
    ) -> Tuple[float, float, List[Tuple[float, float]]]:
        """Return (ax_nom, delta_nom, transformed_waypoints_cur_ego)."""
        v = max(0.0, obs.speed_ms)
        ld = max(self.lookahead_min, self.lookahead_min + self.lookahead_gain * v)

        if plan is not None and plan.waypoints_xy:
            wps = transform_waypoints_se2(plan.waypoints_xy, plan.stamp_pose, obs.pose)
            tgt_ms = max(0.0, plan.target_speed_kmh / 3.6)
        else:
            # Safe lane-keep fallback before first slow-system plan arrives
            wps = [(cx, cy) for cx, cy in obs.center_rel if cx > 1.0][:10]
            tgt_ms = max(0.0, default_kmh / 3.6)

        # Pick pure-pursuit lookahead target point
        ahead = [(x, y) for x, y in wps if x > 1.5]
        if ahead:
            tx, ty = min(ahead, key=lambda p: abs(math.hypot(p[0], p[1]) - ld))
            dist2 = max(1.0, tx * tx + ty * ty)
            curvature = 2.0 * ty / dist2
            delta_nom = math.atan(self.L * curvature)
        else:
            # Fallback Stanley-like heading + lateral error feedback
            delta_nom = -obs.heading_err_rad - math.atan2(0.8 * obs.lane_offset, max(3.0, v))

        # Curvature-aware speed moderation (keeps nominal proposal smooth)
        ax_nom = self.speed_kp * (tgt_ms - v)
        ax_nom = max(-6.5, min(2.6, ax_nom))
        delta_nom = max(-0.45, min(0.45, delta_nom))
        return ax_nom, delta_nom, wps

    def to_carsim_action(
        self,
        ax_cmd: float,
        delta_rad: float,
        v_ms: float,
        dt: float,
        exports: Dict[str, Any],
    ) -> List[float]:
        """Convert [ax (m/s^2), front-wheel angle (rad)] to CarSim [throttle, brake_MPa, steer_sw_deg]."""
        # Online steering-ratio adaptation from CarSim exports when available
        try:
            sw_meas = float(exports.get("Steer_SW", 0.0))
            fl = float(exports.get("Steer_L1", 0.0))
            fr = float(exports.get("Steer_R1", 0.0))
            avg_fw = 0.5 * (fl + fr)
            if abs(avg_fw) > 1.5 and abs(sw_meas) > 10.0:
                ratio = sw_meas / avg_fw
                if 8.0 <= ratio <= 30.0:
                    self.steer_ratio = 0.92 * self.steer_ratio + 0.08 * ratio
        except (TypeError, ValueError):
            pass

        sw_deg = math.degrees(delta_rad) * self.steer_ratio
        sw_deg = max(-540.0, min(540.0, sw_deg))

        if ax_cmd >= 0.0:
            self._v_err_int = max(-0.2, min(0.4, self._v_err_int + 0.05 * ax_cmd * dt))
            thr = max(0.0, min(1.0, 0.14 + 0.24 * ax_cmd + self._v_err_int))
            brk = 0.0
        else:
            self._v_err_int *= 0.85
            thr = 0.0
            brk = max(0.0, min(self.brake_max_mpa, (-ax_cmd / 7.5) * self.brake_max_mpa))
        return [thr, brk, sw_deg]

    def simulate_safe_trajectory(
        self,
        ax_safe: float,
        delta_safe: float,
        v_ms: float,
        heading_err_rad: float,
        L: float,
        K_us: float,
        horizon_s: float = 1.6,
        steps: int = 10,
    ) -> List[Tuple[float, float]]:
        """Roll out the shielded control action for crisp 3D/2D GUI visualization."""
        dt = horizon_s / steps
        x, y, psi, v = 0.0, 0.0, heading_err_rad * 0.25, max(0.5, v_ms)
        pts = [(0.0, 0.0)]
        for _ in range(steps):
            beta = math.atan(0.5 * math.tan(delta_safe))
            yr = (v / L) * math.tan(delta_safe) / (1.0 + K_us * v * v)
            x += v * math.cos(psi + beta) * dt
            y += v * math.sin(psi + beta) * dt
            psi = wrap_angle(psi + yr * dt)
            v = max(0.0, v + ax_safe * dt)
            pts.append((x, y))
        return pts
