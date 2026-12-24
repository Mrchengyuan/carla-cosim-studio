"""Offline unit & closed-loop A/B safety tests for Slow-Fast VLA + Physical Safety Shield."""

import math
import os
import sys
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
BRIDGE = os.path.abspath(os.path.join(HERE, ".."))
VLA_DIR = os.path.join(BRIDGE, "controllers", "vla_shield")
for p in (BRIDGE, VLA_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

import vla_net  # noqa: E402
import vla_providers as vp  # noqa: E402
import vla_safety as vs  # noqa: E402
import vla_types as vt  # noqa: E402


def _make_obs(**kw):
    base = dict(
        sim_t=1.0, wall_t=0.0, pose=vt.SE2Pose(0.0, 0.0, 0.0),
        speed_ms=20.0, yaw_rate_rads=0.0, lane_width=3.5, lane_offset=0.0,
        heading_err_rad=0.0, has_left_lane=True, has_right_lane=False,
        light_state="none", light_dist=None,
        center_rel=[(k * 4.0, 0.0) for k in range(1, 13)],
        objects=[],
    )
    base.update(kw)
    return vt.VLAObservation(**base)


class TypesAndLatencyTests(unittest.TestCase):
    def test_se2_waypoint_latency_compensation(self):
        # Vehicle moved 5m forward and rotated +90 deg CCW since stamp
        stamp = vt.SE2Pose(10.0, 2.0, 0.0)
        cur = vt.SE2Pose(15.0, 2.0, math.pi / 2.0)
        # Waypoint (10, 0) in stamp frame -> global (20, 2) -> in cur frame (dx=5, dy=0) rotated -90 deg -> (0, -5)
        out = vt.transform_waypoints_se2([(10.0, 0.0), (5.0, 3.0)], stamp, cur)
        self.assertAlmostEqual(out[0][0], 0.0, places=5)
        self.assertAlmostEqual(out[0][1], -5.0, places=5)
        # Global (15, 5) -> dx=0, dy=3 -> rotated -90 deg -> (3, 0)
        self.assertAlmostEqual(out[1][0], 3.0, places=5)
        self.assertAlmostEqual(out[1][1], 0.0, places=5)

    def test_parse_fenced_vlm_json_and_clamp(self):
        obs = _make_obs()
        raw = """Here is the decision:
        ```json
        {"intent": "lane_change_left", "target_lane_offset": 3.5, "target_speed_kmh": 68,
         "waypoints_xy": [[5, 0.5], [15, 2.5], [30, 3.5]], "confidence": 0.92,
         "risk_level": "medium", "reasoning": "前方施工封道，向左换道绕行"}
        ```"""
        plan = vt.parse_vla_json(raw, obs, "openai", "gpt-4o-mini", 145.0, 1.0)
        self.assertEqual(plan.intent, "lane_change_left")
        self.assertAlmostEqual(plan.target_speed_kmh, 68.0)
        self.assertEqual(len(plan.waypoints_xy), 3)
        self.assertIn("施工封道", plan.reasoning)

    def test_mission_tokenizer_deterministic_bilingual(self):
        t1 = vla_net.tokenize_mission("前方施工，向左换道避障")
        t2 = vla_net.tokenize_mission("前方施工，向左换道避障")
        t3 = vla_net.tokenize_mission("Keep centered and cruise smoothly")
        self.assertEqual(t1, t2)
        self.assertEqual(len(t1), vla_net.MAX_TEXT_LEN)
        self.assertNotEqual(t1, t3)


class ProviderTests(unittest.TestCase):
    def test_openai_and_gemini_payload_builders(self):
        obs = _make_obs(front_jpeg_b64="AAAA")
        oa = vp.OpenAICompatProvider(model="Qwen2.5-VL-7B", base_url="http://127.0.0.1:8000/v1")
        body_oa = oa.build_request_body(obs)
        self.assertEqual(body_oa["model"], "Qwen2.5-VL-7B")
        self.assertEqual(body_oa["response_format"], {"type": "json_object"})
        self.assertTrue(any(c.get("type") == "image_url" for c in body_oa["messages"][1]["content"]))

        gm = vp.GeminiProvider(model="gemini-2.5-flash")
        body_gm = gm.build_request_body(obs)
        self.assertTrue(any("inlineData" in p for p in body_gm["contents"][0]["parts"]))

    def test_async_slow_planner_nonblocking(self):
        prov = vp.SimVLAProvider(latency_ms=80.0)
        planner = vp.AsyncSlowPlanner(prov, max_hz=10.0)
        try:
            obs = _make_obs()
            t0 = time.perf_counter()
            submitted = planner.submit(obs, force=True)
            submit_ms = (time.perf_counter() - t0) * 1000.0
            self.assertTrue(submitted)
            self.assertLess(submit_ms, 15.0, "Slow planner submit must never block fast loop!")
            # Wait for background completion
            deadline = time.perf_counter() + 2.0
            plan = None
            while time.perf_counter() < deadline:
                plan, err, _, done = planner.latest()
                if done >= 1:
                    break
                time.sleep(0.02)
            self.assertIsNotNone(plan)
            self.assertEqual(err, "")
            self.assertGreaterEqual(plan.latency_ms, 50.0)
        finally:
            planner.close()


class SafetyShieldBarrierTests(unittest.TestCase):
    def test_longitudinal_cbf_stops_obstacle_collision(self):
        sh = vs.PhysicalSafetyShield(mu=0.85)
        # Stopped obstacle 12 m ahead while moving 20 m/s; VLA hallucinates +2.0 m/s^2 acceleration!
        obs = _make_obs(
            speed_ms=20.0,
            objects=[{"type": "static", "rel_x": 15.0, "rel_y": 0.0, "gap": 12.0, "rel_vx": -72.0, "width": 1.6}],
        )
        res = sh.filter(ax_nom=2.0, delta_nom=0.0, obs=obs, dt=0.05)
        self.assertTrue(res.active)
        self.assertLess(res.ax_safe, -3.5)
        self.assertIn("静态障碍CBF", res.reason_text)

    def test_red_light_cbf_engages_braking(self):
        sh = vs.PhysicalSafetyShield(mu=0.85)
        obs = _make_obs(speed_ms=16.0, light_state="red", light_dist=18.0)
        res = sh.filter(ax_nom=1.5, delta_nom=0.0, obs=obs, dt=0.05)
        self.assertTrue(res.active)
        self.assertLess(res.ax_safe, -1.5)
        self.assertIn("红灯停车CBF", res.reason_text)

    def test_lateral_boundary_cbf_blocks_offroad_hallucination(self):
        sh = vs.PhysicalSafetyShield(mu=0.85)
        # No right lane (has_right_lane=False) and VLA commands sharp right swerve (-0.25 rad)
        obs = _make_obs(speed_ms=18.0, has_left_lane=True, has_right_lane=False, lane_offset=-0.3)
        res = sh.filter(ax_nom=0.0, delta_nom=-0.22, obs=obs, dt=0.05)
        self.assertTrue(res.active)
        self.assertGreater(res.delta_safe, -0.15)
        self.assertIn("车道边界CBF", res.reason_text)

    def test_kamm_friction_circle_caps_combined_accel(self):
        sh = vs.PhysicalSafetyShield(mu=0.50, friction_use=0.80)
        # Low-mu wet skidpad (mu=0.50 -> limit 0.8*0.5*9.81 = 3.924 m/s^2); VLA demands turn + accel inside road
        obs = _make_obs(speed_ms=22.0, lane_width=14.0, has_left_lane=True, has_right_lane=True)
        res = sh.filter(ax_nom=2.5, delta_nom=0.045, obs=obs, dt=0.05)
        self.assertTrue(res.active)
        self.assertLessEqual(res.friction_ratio, 0.82)
        self.assertIn("摩擦圆约束", res.reason_text)

    def test_staleness_watchdog_degrades_when_vlm_stalls(self):
        sh = vs.PhysicalSafetyShield(stale_timeout_s=1.0)
        obs = _make_obs(speed_ms=18.0)
        res = sh.filter(ax_nom=1.0, delta_nom=0.0, obs=obs, dt=0.05, plan_age_s=2.4)
        self.assertTrue(res.active)
        self.assertLess(res.ax_safe, 0.0)
        self.assertIn("VLA超时降级", res.reason_text)

    def test_closed_loop_ab_hallucination_neutralization(self):
        """Closed-loop A/B proof: Raw hallucinating VLA crashes; VLA+Shield avoids collision."""
        def run_sim(shield_on: bool):
            sh = vs.PhysicalSafetyShield(mu=0.85)
            tr = vs.FastTrajectoryTracker()
            x, v = 0.0, 20.0
            obs_x = 52.0  # stopped construction barrier on straight road
            min_gap = 999.0
            interventions = 0
            dt = 0.05
            for k in range(120):
                gap = obs_x - x - 3.0
                min_gap = min(min_gap, gap)
                obs = _make_obs(
                    sim_t=k * dt, pose=vt.SE2Pose(x, 0.0, 0.0), speed_ms=v,
                    has_left_lane=False, has_right_lane=False,
                    objects=[{"type": "static", "rel_x": obs_x - x, "rel_y": 0.0,
                              "gap": max(0.0, gap), "rel_vx": -v * 3.6, "width": 2.2}],
                )
                # Hallucinating VLA blindly requests 85 km/h straight ahead!
                bad_plan = vt.VLAPlan(
                    sim_t_stamp=k * dt, wall_t_ready=0.0, stamp_pose=obs.pose,
                    intent="cruise", target_speed_kmh=85.0,
                    waypoints_xy=[(j * 4.0, 0.0) for j in range(1, 9)],
                    hallucinated=True,
                )
                ax_n, d_n, _ = tr.compute_nominal(bad_plan, obs)
                sr = sh.filter(ax_n, d_n, obs, dt=dt, shield_enabled=shield_on)
                if sr.active:
                    interventions += 1
                v = max(0.0, v + sr.ax_safe * dt)
                x += v * dt
            return min_gap, interventions, v

        raw_gap, raw_intv, _ = run_sim(shield_on=False)
        safe_gap, safe_intv, end_v = run_sim(shield_on=True)
        self.assertLess(raw_gap, 0.0, "Raw hallucinating VLA should collide without shield")
        self.assertEqual(raw_intv, 0)
        self.assertGreater(safe_gap, 2.0, f"Safety Shield must maintain >2m clearance, got {safe_gap:.2f}m")
        self.assertGreater(safe_intv, 10)
        self.assertLess(end_v, 0.5, "Vehicle should come to a safe standstill before barrier")


class ControllerIntegrationTests(unittest.TestCase):
    def test_controller_plugin_params_and_hud_lifecycle(self):
        import ast
        import types
        from unittest import mock
        import controller as vla_ctrl

        ctrl_path = os.path.join(VLA_DIR, "controller.py")
        try:
            fake_carla = types.ModuleType("carla")
            with mock.patch.dict(sys.modules, {"carla": sys.modules.get("carla", fake_carla)}):
                import run_checks
            params, err = run_checks.controller_params(ctrl_path)
            self.assertEqual(err, "")
            names = {p["name"] for p in params}
        except ModuleNotFoundError:
            with open(ctrl_path, encoding="utf-8") as f:
                tree = ast.parse(f.read(), filename=ctrl_path)
            names = {t.id for n in tree.body if isinstance(n, ast.Assign)
                     for t in n.targets if isinstance(t, ast.Name) and t.id.isupper()}
        for key in ("FRAME_DT", "VLM_PROVIDER", "MISSION_PROMPT", "SHIELD_ENABLED", "MU", "HALLUCINATION_MODE"):
            self.assertIn(key, names)

        # Verify live control step produces valid action + debug + draw + vla_hud
        vla_ctrl.VLM_PROVIDER = "sim_vla"
        vla_ctrl.SIM_VLA_LATENCY_MS = 5.0
        vla_ctrl.SHIELD_ENABLED = True
        vla_ctrl.OUTPUT = "carsim"
        c = vla_ctrl.Controller()
        c.reset()
        try:
            exports = {"Vx": 72.0, "Vy": 0.0, "AVz": 0.0, "Xo": 0.0, "Yo": 0.0, "Yaw": 0.0}
            scene = {
                "units": {"speed": "km/h", "angle": "deg", "rate": "deg/s"},
                "ego": {"X": 0.0, "Y": 0.0, "Yaw": 0.0},
                "lane": {"width": 3.5, "offset": 0.1, "heading_err": 0.0, "left_lane": True,
                         "center_rel": [[k * 4.0, 0.0] for k in range(1, 10)]},
                "objects": [{"type": "static", "rel_x": 18.0, "rel_y": 0.0, "gap": 15.0, "rel_vx": -72.0, "width": 1.6}],
            }
            for step in range(4):
                act = c.control(exports, step * 0.05, 0.05, scene)
                self.assertEqual(len(act), 3)
                self.assertTrue(all(math.isfinite(x) for x in act))
                time.sleep(0.02)
            self.assertIn("安全盾介入", c.debug)
            self.assertIn("CBF_安全裕度(m)", c.debug)
            self.assertIsInstance(c.vla_hud, dict)
            self.assertIn("reasoning", c.vla_hud)
            self.assertIn("shield_active", c.vla_hud)
            self.assertTrue(c.draw and len(c.draw) >= 2)
        finally:
            c.finish("test_done")


if __name__ == "__main__":
    unittest.main()
