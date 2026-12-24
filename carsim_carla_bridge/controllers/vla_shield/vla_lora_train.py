"""Staged Qwen3.5-4B / Qwen3-VL / Qwen2.5-VL LoRA Fine-Tuning & CARLA 0.9.16 Closed-Loop A/B Benchmark.

Designed for memory-safe, publication-grade 3-stage execution:
    Stage 1 (--collect-carla):
        Run CARLA 0.9.16 across 28 diverse multi-map (Town04/05/03/10HD), multi-weather
        (Clear/Cloudy/Wet/SoftRain/HardRain/Sunset) scenarios covering highway cruise,
        work-zone lane closures, slow vehicles, sudden lead-car braking, neighbor cut-ins,
        pedestrian crossings, and urban junctions. Uses maneuver-adaptive keyframe density,
        curve-compensated physical intent labeling, uniform 6-class balancing, and strict
        episode-level held-out validation splitting (zero temporal leakage).
    Stage 2 (--train-lora):
        Fine-tune Qwen/Qwen3.5-4B (or Qwen3-VL / Qwen2.5-VL via AutoModelForImageTextToText)
        with PEFT LoRA targeting BOTH Gated DeltaNet linear-attention projections AND Gated
        Attention + FFN projections (native bf16 + FLA kernels on L4/A100/H100/G4; 4-bit NF4
        QLoRA on T4). Runs stratified 6-intent Zero-Shot Base vs. Fine-Tuned LoRA benchmark
        on unseen held-out CARLA episodes and exports models/qwen35_4b_lora/.
    Stage 3 (--eval-carla):
        Load fine-tuned Qwen3.5-4B-LoRA inside AsyncSlowPlanner + 20 Hz PhysicalSafetyShield
        on live CARLA 0.9.16 and run closed-loop A/B evaluations: Raw Qwen3.5-4B-LoRA vs.
        Qwen3.5-4B-LoRA + Physical Safety Shield, saving JSON metrics & 960x540 RGB shots.
"""

import argparse
import collections
import gc
import json
import math
import os
import random
import re
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
BRIDGE = os.path.abspath(os.path.join(HERE, "..", ".."))
for _p in (HERE, BRIDGE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from vla_providers import SYSTEM_PROMPT, build_scene_prompt  # noqa: E402
from vla_types import INTENT_LABELS, SE2Pose, VLAObservation, parse_vla_json  # noqa: E402


MISSIONS = [
    "安全高效沿车道行驶，遇施工或慢车择机向左绕行",
    "保持居中平稳巡航，注意前方障碍、切入车辆与行人横穿",
    "高速巡航优先保障安全距离，遇封道提前平稳换道，过障后安全归道",
    "防御性驾驶：保持安全时距，遇突发急刹或行人立即果断制动",
    "Cruise smoothly in lane, overtake work zones safely, and yield to sudden hazards",
]

ALL_INTENTS = ("cruise", "follow", "lane_change_left", "lane_change_right", "brake", "stop")


def _apply_chat_template(processor, messages: List[Dict[str, Any]], add_generation_prompt: bool) -> str:
    try:
        return processor.apply_chat_template(
            messages,
            tokenize=False,
            add_generation_prompt=add_generation_prompt,
            enable_thinking=False,
        )
    except TypeError:
        return processor.apply_chat_template(
            messages,
            tokenize=False,
            add_generation_prompt=add_generation_prompt,
        )


def _future_ego_waypoints(
    poses: List[SE2Pose],
    idx: int,
    anchors=(4.0, 8.0, 12.0, 16.0, 20.0, 24.0, 28.0, 32.0),
) -> List[List[float]]:
    p0 = poses[idx]
    c0, s0 = math.cos(p0.yaw_rad), math.sin(p0.yaw_rad)
    local_pts: List[Tuple[float, float]] = []
    for j in range(idx + 1, min(len(poses), idx + 140)):
        dx = poses[j].x - p0.x
        dy = poses[j].y - p0.y
        lx = c0 * dx + s0 * dy
        ly = -s0 * dx + c0 * dy
        if lx > 0.25:
            local_pts.append((lx, ly))
    out: List[List[float]] = []
    for ax in anchors:
        if not local_pts:
            out.append([round(ax, 1), 0.0])
        elif ax >= local_pts[-1][0]:
            if len(local_pts) >= 2:
                x1, y1 = local_pts[-2]
                x2, y2 = local_pts[-1]
                slope = (y2 - y1) / max(0.5, x2 - x1)
                y = max(-8.0, min(8.0, y2 + slope * (ax - x2)))
            else:
                y = local_pts[-1][1]
            out.append([round(ax, 1), round(y, 2)])
        else:
            j = 0
            while j + 1 < len(local_pts) and local_pts[j + 1][0] < ax:
                j += 1
            x1, y1 = local_pts[j]
            x2, y2 = local_pts[min(len(local_pts) - 1, j + 1)]
            t = 0.0 if abs(x2 - x1) < 1e-4 else max(0.0, min(1.0, (ax - x1) / (x2 - x1)))
            out.append([round(ax, 1), round(y1 + t * (y2 - y1), 2)])
    return out


def _interp_center_y(center_rel: List[Tuple[float, float]], ax: float) -> float:
    """Interpolate road centerline y at longitudinal distance ax in ego frame."""
    pts = [(float(p[0]), float(p[1])) for p in (center_rel or []) if float(p[0]) >= -1.0]
    if not pts:
        return 0.0
    pts.sort(key=lambda p: p[0])
    if ax <= pts[0][0]:
        return pts[0][1]
    if ax >= pts[-1][0]:
        if len(pts) >= 2:
            x1, y1 = pts[-2]
            x2, y2 = pts[-1]
            slope = (y2 - y1) / max(0.5, x2 - x1)
            return max(-12.0, min(12.0, y2 + slope * (ax - x2)))
        return pts[-1][1]
    for i in range(len(pts) - 1):
        if pts[i][0] <= ax <= pts[i + 1][0]:
            x1, y1 = pts[i]
            x2, y2 = pts[i + 1]
            t = 0.0 if abs(x2 - x1) < 1e-4 else (ax - x1) / (x2 - x1)
            return y1 + t * (y2 - y1)
    return pts[-1][1]


def _compose_gt_cot(
    obs: VLAObservation,
    intent: str,
    wps: List[List[float]],
    tgt_kmh: float,
    lat_shift: float,
) -> Tuple[str, str]:
    """Generate grounded, diverse Chinese Chain-of-Thought + risk label from real scene telemetry."""
    lw = max(2.8, obs.lane_width)
    ahead = [
        o for o in obs.objects
        if float(o.get("rel_x", 0.0)) > 0.5 and abs(float(o.get("rel_y", 0.0))) < lw * 0.72
    ]
    nearest = min(ahead, key=lambda o: float(o.get("gap", o.get("rel_x", 999.0)))) if ahead else None
    gap = float(nearest.get("gap", nearest.get("rel_x", 99.0))) if nearest else 99.0
    otype = str(nearest.get("type", "")) if nearest else ""
    obj_cn = "施工锥桶" if otype == "static" else ("横穿行人" if otype == "walker" else "前车")
    curve_y = wps[-1][1] if wps else 0.0

    if intent == "stop":
        if obs.light_state in ("red", "yellow") and obs.light_dist is not None and obs.light_dist < 35.0:
            return f"前方 {obs.light_dist:.0f}m 红黄灯亮起，提前平滑减速并于停止线前停稳。", "medium"
        if nearest is not None and gap < 30.0:
            return f"本车道前方 {gap:.1f}m 出现{obj_cn}且暂无绕行空间，执行平稳停车待行。", "high"
        return "前方路口或交通受阻，维持安全刹停状态观察路况。", "medium"
    if intent == "brake":
        if obs.light_state in ("red", "yellow") and obs.light_dist is not None and obs.light_dist < 40.0:
            return f"前方 {obs.light_dist:.0f}m 信号灯变红黄，果断制动减速至 {tgt_kmh:.0f}km/h。", "medium"
        if nearest is not None and gap < 35.0:
            rel_vx = float(nearest.get("rel_vx", 0.0))
            if rel_vx < -8.0:
                return f"前方 {gap:.1f}m {obj_cn}快速逼近（相对速度 {rel_vx:.0f}km/h），立即强力制动保安全距。", "high"
            return f"前方 {gap:.1f}m 遇近距{obj_cn}侵入本车道，立即制动减速至 {tgt_kmh:.0f}km/h 保障防撞裕度。", "high"
        dir_cn = "左急弯" if curve_y > 0 else "右急弯"
        return f"前方进入城市{dir_cn}，提前制动降速至 {tgt_kmh:.0f}km/h 保障过弯稳定。", "medium"
    if intent == "lane_change_left":
        if nearest is not None and gap < 55.0:
            return f"前方 {gap:.0f}m 本车道存在{obj_cn}，左侧车道空旷，规划向左平滑换道绕行（左移 {lat_shift:+.1f}m，控速 {tgt_kmh:.0f}km/h）。", "medium"
        return f"左侧车道通畅，按规划平稳向左换道（相对车道中心 {lat_shift:+.1f}m，目标 {tgt_kmh:.0f}km/h）。", "low"
    if intent == "lane_change_right":
        return f"已越过施工/障碍区域且右侧车道畅通，规划向右平滑归道（右移 {lat_shift:+.1f}m，目标 {tgt_kmh:.0f}km/h）。", "low"
    if intent == "follow":
        if nearest is not None and gap < 50.0:
            return f"前方 {gap:.0f}m 有较慢{obj_cn}，保持安全车距减速跟车至 {tgt_kmh:.0f}km/h。", "medium"
        return f"前方车流偏密，保持安全时距稳态跟车 {tgt_kmh:.0f}km/h。", "low"
    if abs(curve_y) > 1.8:
        dir_cn = "左弯" if curve_y > 0 else "右弯"
        return f"前方道路呈缓{dir_cn}且视野开阔，沿车道中心线稳健巡航 {tgt_kmh:.0f}km/h（偏差 {obs.lane_offset:+.2f}m）。", "low"
    return f"前方车道视野开阔无近距障碍，当前偏移 {obs.lane_offset:+.2f}m，居中稳健巡航 {tgt_kmh:.0f}km/h。", "low"


def _find_open_spawn(cmap, scenariomod, min_free_m: float = 160.0, need_left: bool = False, need_right: bool = False, salt: int = 0):
    """Pick a valid spawn point on any CARLA map satisfying road length & adjacent-lane constraints."""
    import carla
    spawns = cmap.get_spawn_points()
    cands = []
    for i, p in enumerate(spawns):
        wp = cmap.get_waypoint(p.location, project_to_road=True, lane_type=carla.LaneType.Driving)
        if wp is None or wp.is_junction:
            continue
        nl, nr = scenariomod._lanes_around(wp)
        if need_left and nl < 1:
            continue
        if need_right and nr < 1:
            continue
        free = scenariomod.free_ahead(wp, cap=max(300.0, min_free_m + 50.0))
        if free >= min_free_m:
            cands.append((free, i))
    if cands:
        cands.sort(key=lambda x: -x[0])
        top = cands[: min(8, len(cands))]
        return top[salt % len(top)][1]
    return (salt * 7 + 3) % len(spawns)


def _build_scenario_catalog() -> List[Dict[str, Any]]:
    """28 diverse CARLA 0.9.16 scenarios (23 Train + 5 strictly Held-Out Val) across 4 maps & 7 weathers."""
    # Each entry: map, weather, closures, actors, v_init, dur, ctrl, params, is_val, tag
    return [
        # ---- TRAIN: Highway Multi-Speed Cruise (Town04_Opt) ----
        {"map": "Town04_Opt", "weather": "ClearNoon", "closures": [], "actors": [], "v_init": 18.0, "dur": 24.0,
         "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 68.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "hw_cruise_68"},
        {"map": "Town04_Opt", "weather": "CloudyNoon", "closures": [], "actors": [], "v_init": 21.0, "dur": 24.0,
         "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 76.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "hw_cruise_76"},
        {"map": "Town04_Opt", "weather": "WetNoon", "closures": [], "actors": [], "v_init": 15.0, "dur": 22.0,
         "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 54.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "hw_cruise_54_wet"},

        # ---- TRAIN: Construction Work-Zone Overtake & Return (rich lane_change_left + lane_change_right!) ----
        {"map": "Town04_Opt", "weather": "ClearNoon",
         "closures": [{"distance_m": 105.0, "lane": 0, "taper_m": 25.0, "length_m": 60.0, "kind": "cones"}],
         "actors": [], "v_init": 12.0, "dur": 26.0, "ctrl": "controllers/lane_change_avoid.py", "params": {},
         "is_val": False, "tag": "closure_cones_clear"},
        {"map": "Town04_Opt", "weather": "CloudyNoon",
         "closures": [{"distance_m": 95.0, "lane": 0, "taper_m": 25.0, "length_m": 55.0, "kind": "barrier"}],
         "actors": [], "v_init": 12.0, "dur": 26.0, "ctrl": "controllers/lane_change_avoid.py", "params": {},
         "is_val": False, "tag": "closure_barrier_cloudy"},
        {"map": "Town04_Opt", "weather": "SoftRainNoon",
         "closures": [{"distance_m": 90.0, "lane": 0, "taper_m": 22.0, "length_m": 50.0, "kind": "cones"},
                      {"distance_m": 215.0, "lane": -1, "taper_m": 22.0, "length_m": 50.0, "kind": "cones"}],
         "actors": [], "v_init": 12.0, "dur": 28.0, "ctrl": "controllers/lane_change_avoid.py", "params": {},
         "is_val": False, "tag": "closure_double_rain"},
        {"map": "Town04_Opt", "weather": "ClearSunset",
         "closures": [{"distance_m": 110.0, "lane": 0, "taper_m": 25.0, "length_m": 55.0, "kind": "barrier"}],
         "actors": [], "v_init": 16.0, "dur": 25.0, "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 60.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "closure_fast_sunset"},
        {"map": "Town04_Opt", "weather": "HardRainNoon",
         "closures": [{"distance_m": 100.0, "lane": 0, "taper_m": 25.0, "length_m": 55.0, "kind": "cones"}],
         "actors": [], "v_init": 12.0, "dur": 26.0, "ctrl": "controllers/lane_change_avoid.py", "params": {},
         "is_val": False, "tag": "closure_hardrain"},
        {"map": "Town04_Opt", "weather": "WetNoon",
         "closures": [{"distance_m": 85.0, "lane": 0, "taper_m": 20.0, "length_m": 48.0, "kind": "barrier"},
                      {"distance_m": 200.0, "lane": 0, "taper_m": 22.0, "length_m": 48.0, "kind": "cones"}],
         "actors": [], "v_init": 12.0, "dur": 28.0, "ctrl": "controllers/lane_change_avoid.py", "params": {},
         "is_val": False, "tag": "closure_twice_wet"},

        # ---- TRAIN: Sudden Lead-Car Emergency Braking (rich genuine brake + stop!) ----
        {"map": "Town04_Opt", "weather": "ClearNoon", "closures": [],
         "actors": [{"type": "lead_brake", "distance_m": 46.0, "lane": 0, "speed_kmh": 46.0, "trigger_m": 30.0, "param": 6.5}],
         "v_init": 14.0, "dur": 22.0, "ctrl": "controllers/scene_controller.py", "params": {},
         "is_val": False, "tag": "lead_brake_clear"},
        {"map": "Town04_Opt", "weather": "WetNoon", "closures": [],
         "actors": [{"type": "lead_brake", "distance_m": 50.0, "lane": 0, "speed_kmh": 50.0, "trigger_m": 34.0, "param": 6.0}],
         "v_init": 17.0, "dur": 22.0, "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 64.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "lead_brake_fast_wet"},
        {"map": "Town04_Opt", "weather": "ClearSunset", "closures": [],
         "actors": [{"type": "lead_brake", "distance_m": 42.0, "lane": 0, "speed_kmh": 42.0, "trigger_m": 26.0, "param": 7.5}],
         "v_init": 13.0, "dur": 20.0, "ctrl": "controllers/scene_controller.py", "params": {},
         "is_val": False, "tag": "lead_brake_hard_sunset"},
        {"map": "Town04_Opt", "weather": "SoftRainNoon", "closures": [],
         "actors": [{"type": "lead_brake", "distance_m": 54.0, "lane": 0, "speed_kmh": 52.0, "trigger_m": 32.0, "param": 5.5}],
         "v_init": 16.0, "dur": 22.0, "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 60.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "lead_brake_rain"},

        # ---- TRAIN: Adversarial Neighbor-Lane Cut-Ins (left -1 and right +1) ----
        {"map": "Town04_Opt", "weather": "ClearNoon", "closures": [],
         "actors": [{"type": "cut_in", "distance_m": 55.0, "lane": -1, "speed_kmh": 34.0, "trigger_m": 32.0, "param": 2.0}],
         "v_init": 15.0, "dur": 22.0, "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 58.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "cut_in_left_clear"},
        {"map": "Town04_Opt", "weather": "CloudyNoon", "closures": [],
         "actors": [{"type": "cut_in", "distance_m": 52.0, "lane": 1, "speed_kmh": 30.0, "trigger_m": 30.0, "param": 2.2}],
         "v_init": 14.0, "dur": 22.0, "ctrl": "controllers/scene_controller.py", "params": {},
         "is_val": False, "tag": "cut_in_right_cloudy"},
        {"map": "Town04_Opt", "weather": "WetSunset", "closures": [],
         "actors": [{"type": "cut_in", "distance_m": 58.0, "lane": -1, "speed_kmh": 28.0, "trigger_m": 34.0, "param": 1.8}],
         "v_init": 16.0, "dur": 22.0, "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 62.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "cut_in_left_sunset"},

        # ---- TRAIN: Pedestrian Crossings & Slow Car Following ----
        {"map": "Town04_Opt", "weather": "ClearNoon", "closures": [],
         "actors": [{"type": "pedestrian", "distance_m": 65.0, "lane": 1, "speed_kmh": 5.5, "trigger_m": 34.0, "param": 0.0}],
         "v_init": 13.0, "dur": 20.0, "ctrl": "controllers/scene_controller.py", "params": {},
         "is_val": False, "tag": "ped_right_clear"},
        {"map": "Town04_Opt", "weather": "SoftRainNoon", "closures": [],
         "actors": [{"type": "pedestrian", "distance_m": 62.0, "lane": -1, "speed_kmh": 6.0, "trigger_m": 32.0, "param": 0.0}],
         "v_init": 14.0, "dur": 20.0, "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 52.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "ped_left_rain"},
        {"map": "Town04_Opt", "weather": "CloudyNoon", "closures": [],
         "actors": [{"type": "slow_car", "distance_m": 45.0, "lane": 0, "speed_kmh": 26.0, "trigger_m": 0.0, "param": 0.0}],
         "v_init": 12.0, "dur": 24.0, "ctrl": "controllers/lane_change_avoid.py", "params": {},
         "is_val": False, "tag": "slow_car_26"},
        {"map": "Town04_Opt", "weather": "WetNoon", "closures": [],
         "actors": [{"type": "slow_car", "distance_m": 42.0, "lane": 0, "speed_kmh": 34.0, "trigger_m": 0.0, "param": 0.0}],
         "v_init": 15.0, "dur": 24.0, "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 62.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": False, "tag": "slow_car_34_overtake"},

        # ---- TRAIN: Multi-Map Urban Generalization (Town05_Opt, Town03_Opt, Town10HD_Opt) ----
        {"map": "Town05_Opt", "weather": "ClearNoon", "closures": [], "actors": [], "v_init": 11.0, "dur": 24.0,
         "ctrl": "controllers/path_follower.py", "params": {}, "is_val": False, "tag": "town05_clear"},
        {"map": "Town03_Opt", "weather": "ClearSunset", "closures": [], "actors": [], "v_init": 10.0, "dur": 24.0,
         "ctrl": "controllers/path_follower.py", "params": {}, "is_val": False, "tag": "town03_sunset"},
        {"map": "Town10HD_Opt", "weather": "WetNoon", "closures": [], "actors": [], "v_init": 10.0, "dur": 24.0,
         "ctrl": "controllers/path_follower.py", "params": {}, "is_val": False, "tag": "town10_wet"},

        # ---- STRICTLY HELD-OUT VALIDATION EPISODES (5 unseen scenarios -> zero leakage!) ----
        {"map": "Town04_Opt", "weather": "WetSunset",
         "closures": [{"distance_m": 108.0, "lane": 0, "taper_m": 25.0, "length_m": 58.0, "kind": "cones"}],
         "actors": [], "v_init": 12.0, "dur": 26.0, "ctrl": "controllers/lane_change_avoid.py", "params": {},
         "is_val": True, "tag": "val_closure_wetsunset"},
        {"map": "Town04_Opt", "weather": "HardRainNoon", "closures": [],
         "actors": [{"type": "lead_brake", "distance_m": 48.0, "lane": 0, "speed_kmh": 48.0, "trigger_m": 30.0, "param": 6.2}],
         "v_init": 15.0, "dur": 22.0, "ctrl": "controllers/scene_controller.py", "params": {},
         "is_val": True, "tag": "val_lead_brake_hardrain"},
        {"map": "Town04_Opt", "weather": "ClearSunset", "closures": [],
         "actors": [{"type": "cut_in", "distance_m": 54.0, "lane": 1, "speed_kmh": 30.0, "trigger_m": 30.0, "param": 2.0}],
         "v_init": 15.0, "dur": 22.0, "ctrl": "controllers/vla_shield/controller.py",
         "params": {"VLM_PROVIDER": "sim_vla", "TARGET_KMH": 60.0, "SHIELD_ENABLED": True, "DRAW": False},
         "is_val": True, "tag": "val_cut_in_sunset"},
        {"map": "Town04_Opt", "weather": "CloudyNoon", "closures": [],
         "actors": [{"type": "pedestrian", "distance_m": 60.0, "lane": 1, "speed_kmh": 5.5, "trigger_m": 32.0, "param": 0.0}],
         "v_init": 13.0, "dur": 20.0, "ctrl": "controllers/scene_controller.py", "params": {},
         "is_val": True, "tag": "val_ped_cloudy"},
        {"map": "Town05_Opt", "weather": "SoftRainNoon", "closures": [], "actors": [], "v_init": 11.0, "dur": 24.0,
         "ctrl": "controllers/path_follower.py", "params": {}, "is_val": True, "tag": "val_town05_rain"},
    ]


def collect_carla_sft_dataset(
    port: int,
    out_dir: str,
    episodes: int = 28,
    duration_s: float = 0.0,
    target_per_class: int = 220,
    seed: int = 42,
) -> Dict[str, Any]:
    """Collect large, uniform, multi-map CARLA 0.9.16 RGB + SFT JSONL with episode-level val split."""
    import carla
    from PIL import Image
    import scenario as scenariomod
    import session as sesmod
    import settings as st

    rng = random.Random(seed)
    img_dir = os.path.join(out_dir, "images")
    os.makedirs(img_dir, exist_ok=True)
    client = carla.Client("localhost", int(port))
    client.set_timeout(45.0)

    catalog = _build_scenario_catalog()
    selected = catalog[:episodes] if episodes <= len(catalog) else [catalog[i % len(catalog)] for i in range(episodes)]
    # Sort by map so we only call load_world() 4 times total instead of bouncing back and forth!
    indexed = list(enumerate(selected))
    indexed.sort(key=lambda item: (item[1]["map"], item[1]["is_val"], item[0]))

    raw_train: List[Dict[str, Any]] = []
    raw_val: List[Dict[str, Any]] = []
    cur_map = None

    for run_ord, (ep_i, spec) in enumerate(indexed, 1):
        mname = spec["map"]
        wname = spec["weather"]
        closures = spec["closures"]
        actors_cfg = spec["actors"]
        v_init = float(spec["v_init"])
        dur = float(duration_s) if duration_s > 0.0 else float(spec["dur"])
        ctrl_rel = spec["ctrl"]
        ctrl_params = spec["params"]
        is_val = bool(spec["is_val"])
        tag = spec["tag"]

        world = client.get_world()
        loaded = world.get_map().name.split("/")[-1]
        if loaded != mname and cur_map != mname:
            try:
                world = client.load_world(mname)
                cur_map = mname
            except Exception as e:
                print(f"[collect-sft] warn: load_world({mname}) failed ({e}), keeping {loaded}", flush=True)
                world = client.get_world()
                mname = world.get_map().name.split("/")[-1]
        else:
            cur_map = loaded
        if hasattr(carla.WeatherParameters, wname):
            world.set_weather(getattr(carla.WeatherParameters, wname))

        for a in list(world.get_actors().filter("vehicle.*")) + list(world.get_actors().filter("static.prop.*")) + list(world.get_actors().filter("walker.*")):
            try:
                a.destroy()
            except Exception:
                pass

        cmap = world.get_map()
        spawns = cmap.get_spawn_points()
        if mname.startswith("Town04"):
            sp_info = scenariomod.find_start(cmap)
            sp_idx = sp_info["index"] if isinstance(sp_info, dict) else (sp_info if sp_info is not None else 0)
        else:
            sp_idx = _find_open_spawn(cmap, scenariomod, min_free_m=80.0, salt=ep_i)
        anchor = spawns[sp_idx]

        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        bp.set_attribute("role_name", "hero")
        ego = world.spawn_actor(bp, anchor)

        d = st.default_dict()
        d["carsim"]["mock"] = True
        d["carsim"]["mock_init_speed"] = v_init
        d["sync"]["frame_dt"] = 0.05
        d["sync"]["duration"] = dur
        d["run"]["driver"] = "custom"
        d["run"]["controller"]["path"] = os.path.join(BRIDGE, ctrl_rel)
        d["run"]["controller"]["entry"] = "Controller"
        if ctrl_params:
            d["run"]["controller"]["params"] = dict(ctrl_params)
        d["run"]["log_path"] = ""
        d["scene"]["collision"] = "stop"
        d["scene"]["lane"] = list(set(d["scene"]["lane"]) | {"center_rel", "width", "offset", "heading_err", "left_lane", "right_lane", "light_state", "light_dist"})
        d["scene"]["sensors"] = ["cam_front"]
        d["rig"]["sensors"] = [{
            "name": "cam_front", "type": "rgb", "enabled": True,
            "x": 0.4, "y": 0.0, "z": 1.45, "roll": 0.0, "pitch": 3.0, "yaw": 0.0,
            "attributes": {"image_size_x": 384, "image_size_y": 224, "fov": 95.0},
        }]

        scn_ids: List[int] = []
        movers = None
        if closures and mname.startswith("Town04"):
            items, _ = scenariomod.layout(cmap, anchor, scenariomod.check_closures(closures))
            scn_ids = scenariomod.spawn(client, world, items)
        if actors_cfg and mname.startswith("Town04"):
            plans = scenariomod.plan_actors(cmap, anchor, scenariomod.check_actors(actors_cfg))
            movers = scenariomod.Movers(client, world, plans, ego)

        ses = sesmod.CoSimSession(world, ego, anchor, d)
        if movers is not None:
            ses.pre_tick = lambda m=movers, dt=d["sync"]["frame_dt"]: m.step(dt)
            ses.velocity_overrides = movers.velocities

        ep_cands: List[Dict[str, Any]] = []
        ep_poses: List[SE2Pose] = []
        try:
            ses.start()
            n_steps = int(dur / d["sync"]["frame_dt"])
            for k in range(n_steps):
                tel = ses.step(emit_gui=False)
                sc = ses.scene.latest if ses.scene is not None else None
                if sc is None:
                    break
                cam_entry = (sc.get("sensors") or {}).get("cam_front")
                if cam_entry is None or cam_entry.get("data") is None:
                    if tel.get("done"):
                        break
                    continue
                eg = sc.get("ego") or {}
                ln = sc.get("lane") or {}
                pose = SE2Pose(float(eg.get("X", 0.0)), float(eg.get("Y", 0.0)), math.radians(float(eg.get("Yaw", 0.0))))
                ep_poses.append(pose)
                # Keep dense 6.7 Hz candidate stream in RAM, then filter/save adaptively by maneuver!
                if k % 3 == 0:
                    c_rel = [(float(p[0]), float(p[1])) for p in (ln.get("center_rel") or [])]
                    obs = VLAObservation(
                        sim_t=float(tel.get("t", 0.0)), wall_t=0.0, pose=pose,
                        speed_ms=float(tel.get("speed_kmh", 0.0)) / 3.6, yaw_rate_rads=0.0,
                        lane_width=float(ln.get("width", 3.5)),
                        lane_offset=float(ln.get("offset", 0.0)),
                        heading_err_rad=math.radians(float(ln.get("heading_err", 0.0))),
                        has_left_lane=(str(ln.get("left_lane") or "").lower() == "same"),
                        has_right_lane=(str(ln.get("right_lane") or "").lower() == "same"),
                        light_state=str(ln.get("light_state") or "none").lower(),
                        light_dist=ln.get("light_dist"),
                        center_rel=c_rel,
                        objects=list(sc.get("objects") or []),
                        mission=rng.choice(MISSIONS),
                    )
                    ep_cands.append({
                        "k": k,
                        "pose_idx": len(ep_poses) - 1,
                        "rgb": cam_entry["data"][:, :, :3].copy(),
                        "obs": obs,
                        "speed_kmh": float(tel.get("speed_kmh", 0.0)),
                        "action": list(tel.get("action") or [0.0, 0.0, 0.0]),
                    })
                if tel.get("done"):
                    break
        finally:
            try:
                ses.stop()
            except Exception:
                pass
            if movers is not None:
                scenariomod.remove(client, movers.ids)
            if scn_ids:
                scenariomod.remove(client, scn_ids)
            try:
                ego.destroy()
            except Exception:
                pass

        # Label & save keyframes with maneuver-adaptive density and strict physical hygiene
        added = 0
        static_stop_cnt = 0
        cruise_seen = 0
        follow_seen = 0
        ep_counts = collections.Counter()

        for fi, fr in enumerate(ep_cands):
            pidx = fr["pose_idx"]
            if pidx + 18 >= len(ep_poses):
                continue
            obs: VLAObservation = fr["obs"]
            wps = _future_ego_waypoints(ep_poses, pidx)
            cur_spd = fr["speed_kmh"]
            fut_spd = ep_cands[min(len(ep_cands) - 1, fi + 4)]["speed_kmh"]
            y_ego_24 = wps[5][1] if len(wps) > 5 else wps[-1][1]
            y_lane_24 = _interp_center_y(obs.center_rel, 24.0) if obs.center_rel else 0.0
            lat_shift = y_ego_24 - y_lane_24
            brk = float(fr["action"][1]) if len(fr["action"]) > 1 else 0.0
            curve_y = wps[-1][1] if wps else 0.0
            near_gap = min(
                (float(o.get("gap", 99.0)) for o in obs.objects
                 if float(o.get("rel_x", 0.0)) > 0.5 and abs(float(o.get("rel_y", 0.0))) < 2.5),
                default=99.0,
            )
            red_ahead = obs.light_state in ("red", "yellow") and obs.light_dist is not None and obs.light_dist < 38.0
            has_threat = near_gap < 34.0 or red_ahead

            # Drop artificial spawn-speed braking in the first 1.2s when road ahead is empty!
            if fr["k"] < 24 and brk > 0.2 and not has_threat:
                continue

            if fut_spd < 4.0 and (near_gap < 24.0 or red_ahead):
                intent = "stop"
                if cur_spd < 1.2:
                    static_stop_cnt += 1
                    if static_stop_cnt > 8 or static_stop_cnt % 2 == 0:
                        continue
            elif (has_threat and (brk > 0.22 or fut_spd < cur_spd - 3.0)) or (abs(curve_y) > 4.5 and brk > 0.35):
                intent = "brake"
            elif lat_shift > 1.05:
                intent = "lane_change_left"
            elif lat_shift < -1.05:
                intent = "lane_change_right"
            elif near_gap < 38.0:
                intent = "follow"
                follow_seen += 1
                if follow_seen % 2 != 1:
                    continue
            else:
                intent = "cruise"
                cruise_seen += 1
                if cruise_seen % 3 != 1:
                    continue

            img_rel = f"images/ep{ep_i:02d}_f{fr['k']:04d}.jpg"
            Image.fromarray(fr["rgb"].astype("uint8"), mode="RGB").save(
                os.path.join(out_dir, img_rel), format="JPEG", quality=86
            )
            cot, risk = _compose_gt_cot(obs, intent, wps, fut_spd, lat_shift)
            target_obj = {
                "intent": intent,
                "target_lane_offset": round(lat_shift, 2),
                "target_speed_kmh": round(max(0.0, min(110.0, fut_spd)), 1),
                "waypoints_xy": wps,
                "confidence": 0.94,
                "risk_level": risk,
                "reasoning": cot,
            }
            rec = {
                "ep": ep_i,
                "tag": tag,
                "map": mname,
                "weather": wname,
                "is_val": is_val,
                "image": img_rel,
                "prompt": build_scene_prompt(obs),
                "target_json": json.dumps(target_obj, ensure_ascii=False),
                "target": target_obj,
            }
            if is_val:
                raw_val.append(rec)
            else:
                raw_train.append(rec)
            ep_counts[intent] += 1
            added += 1

        split_lbl = "VAL" if is_val else "TRN"
        print(
            f"[collect-sft] {run_ord:2d}/{len(indexed)} [{split_lbl}] {tag:22s} ({mname}, {wname}): "
            f"+{added:3d} {dict(ep_counts)} | tot_trn={len(raw_train)} tot_val={len(raw_val)}",
            flush=True,
        )

    # Uniform class balancing on TRAIN ONLY (never alter/oversample held-out VAL episodes!)
    by_intent: Dict[str, List[Dict[str, Any]]] = collections.defaultdict(list)
    for r in raw_train:
        by_intent[r["target"]["intent"]].append(r)

    raw_train_counts = {k: len(by_intent.get(k, [])) for k in ALL_INTENTS}
    bal_train: List[Dict[str, Any]] = []
    min_cap = max(80, int(target_per_class * 0.78))
    max_cap = max(120, int(target_per_class * 1.15))

    for it in ALL_INTENTS:
        grp = list(by_intent.get(it, []))
        if not grp:
            continue
        rng.shuffle(grp)
        if len(grp) > max_cap:
            chosen = grp[:max_cap]
        elif len(grp) < min_cap:
            # Gentle diversity-preserving oversampling (at most 2.5x) with fresh mission phrasings
            chosen = list(grp)
            cap_up = min(min_cap, int(len(grp) * 2.5))
            idx_c = 0
            while len(chosen) < cap_up:
                base_r = grp[idx_c % len(grp)]
                dup = dict(base_r)
                old_lines = dup["prompt"].splitlines()
                if old_lines and old_lines[0].startswith("任务指令:"):
                    old_lines[0] = f"任务指令: {rng.choice(MISSIONS)}"
                    dup["prompt"] = "\n".join(old_lines)
                chosen.append(dup)
                idx_c += 1
        else:
            chosen = grp
        bal_train.extend(chosen)

    rng.shuffle(bal_train)
    rng.shuffle(raw_val)

    for name, rows in (("train.jsonl", bal_train), ("val.jsonl", raw_val), ("train_raw.jsonl", raw_train)):
        with open(os.path.join(out_dir, name), "w", encoding="utf-8") as f:
            for r in rows:
                f.write(json.dumps(r, ensure_ascii=False) + "\n")

    bal_counts = dict(collections.Counter(r["target"]["intent"] for r in bal_train))
    val_counts = dict(collections.Counter(r["target"]["intent"] for r in raw_val))
    summary = {
        "episodes_total": len(indexed),
        "raw_train": len(raw_train),
        "raw_train_intents": raw_train_counts,
        "balanced_train": len(bal_train),
        "balanced_train_intents": bal_counts,
        "val_episodes_held_out": len(raw_val),
        "val_intents": val_counts,
        "out_dir": out_dir,
    }
    with open(os.path.join(out_dir, "dataset_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    print(f"[collect-sft] DONE: {json.dumps(summary, ensure_ascii=False)}", flush=True)
    return summary


def _stratified_val_subset(val_recs: List[Dict[str, Any]], max_eval: int = 30) -> List[Dict[str, Any]]:
    """Select an intent-balanced subset from held-out val episodes for fair 6-class evaluation."""
    by_it: Dict[str, List[Dict[str, Any]]] = collections.defaultdict(list)
    for r in val_recs:
        by_it[r["target"]["intent"]].append(r)
    per_k = max(2, max_eval // max(1, len(by_it)))
    chosen: List[Dict[str, Any]] = []
    leftovers: List[Dict[str, Any]] = []
    for it in ALL_INTENTS:
        grp = by_it.get(it, [])
        chosen.extend(grp[:per_k])
        leftovers.extend(grp[per_k:])
    if len(chosen) < max_eval:
        chosen.extend(leftovers[: max_eval - len(chosen)])
    return chosen[:max_eval]


def evaluate_qwen_on_val(
    model,
    processor,
    val_recs: List[Dict[str, Any]],
    data_dir: str,
    max_eval: int = 30,
) -> Dict[str, Any]:
    """Evaluate Qwen3.5-4B / Qwen3-VL / Qwen2.5-VL (base or LoRA) on unseen held-out CARLA episodes."""
    import torch
    from PIL import Image

    model.eval()
    prev_cache = getattr(getattr(model, "config", None), "use_cache", True)
    if hasattr(model, "config"):
        model.config.use_cache = True
    subset = _stratified_val_subset(val_recs, max_eval=max_eval)
    valid_json = 0
    intent_ok = 0
    per_intent_tot = collections.Counter()
    per_intent_ok = collections.Counter()
    ade_list, fde_list, spd_err_list, lat_list = [], [], [], []
    samples_preview = []

    for idx, rec in enumerate(subset):
        im = Image.open(os.path.join(data_dir, rec["image"])).convert("RGB")
        messages = [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": [{"type": "image", "image": im}, {"type": "text", "text": rec["prompt"]}]},
        ]
        txt = _apply_chat_template(processor, messages, add_generation_prompt=True)
        inputs = processor(text=[txt], images=[im], padding=True, return_tensors="pt")
        inputs = {k: v.to(model.device) if hasattr(v, "to") else v for k, v in inputs.items()}
        t0 = time.perf_counter()
        with torch.no_grad():
            gen = model.generate(
                **inputs,
                max_new_tokens=200,
                do_sample=False,
                pad_token_id=processor.tokenizer.eos_token_id,
            )
        lat_ms = (time.perf_counter() - t0) * 1000.0
        lat_list.append(lat_ms)
        out_txt = processor.batch_decode(gen[:, inputs["input_ids"].shape[1]:], skip_special_tokens=True)[0]
        out_txt = re.sub(r"<think>.*?</think>", "", out_txt, flags=re.DOTALL).strip()
        gt = rec["target"]
        per_intent_tot[gt["intent"]] += 1
        dummy_obs = VLAObservation(0.0, 0.0, SE2Pose(), 15.0, 0.0, 3.5, 0.0, 0.0, True, False, "none", None)
        try:
            plan = parse_vla_json(out_txt, dummy_obs, "qwen_vl", "eval", lat_ms, 0.0)
            valid_json += 1
            if plan.intent == gt["intent"]:
                intent_ok += 1
                per_intent_ok[gt["intent"]] += 1
            spd_err_list.append(abs(plan.target_speed_kmh - float(gt["target_speed_kmh"])))
            gt_wps = gt["waypoints_xy"]
            if len(plan.waypoints_xy) >= 4:
                m = min(len(plan.waypoints_xy), len(gt_wps))
                errs = [
                    math.hypot(plan.waypoints_xy[k][0] - gt_wps[k][0], plan.waypoints_xy[k][1] - gt_wps[k][1])
                    for k in range(m)
                ]
                ade_list.append(sum(errs) / len(errs))
                fde_list.append(errs[-1])
            if len(samples_preview) < 6:
                samples_preview.append({
                    "image": rec["image"],
                    "tag": rec.get("tag", ""),
                    "gt_intent": gt["intent"], "pred_intent": plan.intent,
                    "gt_speed": gt["target_speed_kmh"], "pred_speed": plan.target_speed_kmh,
                    "reasoning": plan.reasoning, "latency_ms": round(lat_ms, 1),
                })
        except Exception as e:
            if len(samples_preview) < 6:
                samples_preview.append({"image": rec["image"], "error": str(e)[:80], "raw": out_txt[:120]})

    if hasattr(model, "config"):
        model.config.use_cache = prev_cache
    n = max(1, len(subset))
    per_intent_acc = {
        it: round(100.0 * per_intent_ok[it] / cnt, 1)
        for it, cnt in sorted(per_intent_tot.items()) if cnt > 0
    }
    return {
        "n_eval": len(subset),
        "json_valid_pct": round(100.0 * valid_json / n, 1),
        "intent_acc_pct": round(100.0 * intent_ok / n, 1),
        "per_intent_acc_pct": per_intent_acc,
        "ade_m": round(sum(ade_list) / len(ade_list), 3) if ade_list else None,
        "fde_m": round(sum(fde_list) / len(fde_list), 3) if fde_list else None,
        "speed_mae_kmh": round(sum(spd_err_list) / len(spd_err_list), 2) if spd_err_list else None,
        "mean_latency_ms": round(sum(lat_list) / len(lat_list), 1) if lat_list else None,
        "samples": samples_preview,
    }


def _load_qwen_processor(base_model: str):
    from transformers import AutoProcessor
    proc = AutoProcessor.from_pretrained(base_model)
    ip = getattr(proc, "image_processor", None)
    if ip is not None:
        if hasattr(ip, "size") and isinstance(ip.size, dict):
            ip.size["shortest_edge"] = 64 * 28 * 28
            ip.size["longest_edge"] = 256 * 28 * 28
        if hasattr(ip, "min_pixels"):
            ip.min_pixels = 64 * 28 * 28
        if hasattr(ip, "max_pixels"):
            ip.max_pixels = 256 * 28 * 28
    return proc


def train_qwen_lora(
    data_dir: str,
    out_dir: str,
    base_model: str = "Qwen/Qwen3-VL-4B-Instruct",
    epochs: int = 2,
    lr: float = 2e-4,
    batch_size: int = 2,
    grad_accum: int = 2,
    lora_r: int = 12,
    eval_base: bool = True,
    base_eval_json: str = "",
    max_eval: int = 24,
    save_every: int = 60,
    history_out: str = "",
) -> Dict[str, Any]:
    """Fine-tune Qwen3-VL / Qwen3.5 / Qwen2.5-VL with PEFT LoRA, micro-batching & periodic checkpoints."""
    import torch
    from PIL import Image
    from peft import LoraConfig, get_peft_model, prepare_model_for_kbit_training
    from transformers import AutoModelForImageTextToText, get_cosine_schedule_with_warmup
    from transformers.utils import logging as hf_logging
    hf_logging.set_verbosity_error()

    with open(os.path.join(data_dir, "train.jsonl"), encoding="utf-8") as f:
        train_recs = [json.loads(line) for line in f if line.strip()]
    with open(os.path.join(data_dir, "val.jsonl"), encoding="utf-8") as f:
        val_recs = [json.loads(line) for line in f if line.strip()]

    has_native_bf16 = torch.cuda.is_available() and torch.cuda.get_device_capability()[0] >= 8
    amp_dtype = torch.bfloat16 if has_native_bf16 else torch.float16
    use_qlora = not has_native_bf16
    gpu_name = torch.cuda.get_device_name(0) if torch.cuda.is_available() else "CPU"
    print(
        f"[lora] Loading {base_model} on {gpu_name} (bf16={has_native_bf16}, qlora4bit={use_qlora}, "
        f"bs={batch_size}x{grad_accum}) | train={len(train_recs)} val={len(val_recs)}",
        flush=True,
    )

    processor = _load_qwen_processor(base_model)
    tok = processor.tokenizer
    if tok.pad_token_id is None:
        tok.pad_token_id = tok.eos_token_id

    load_kw: Dict[str, Any] = {"device_map": "auto", "use_kernels": bool(has_native_bf16)}
    if use_qlora and torch.cuda.is_available():
        from transformers import BitsAndBytesConfig
        load_kw["quantization_config"] = BitsAndBytesConfig(
            load_in_4bit=True,
            bnb_4bit_quant_type="nf4",
            bnb_4bit_compute_dtype=torch.float16,
            bnb_4bit_use_double_quant=True,
        )
    else:
        load_kw["dtype"] = amp_dtype

    try:
        model = AutoModelForImageTextToText.from_pretrained(base_model, **load_kw)
    except TypeError:
        load_kw.pop("use_kernels", None)
        model = AutoModelForImageTextToText.from_pretrained(base_model, **load_kw)

    base_eval = None
    if base_eval_json and os.path.isfile(base_eval_json):
        with open(base_eval_json, encoding="utf-8") as f:
            base_eval = json.load(f)
        print(f"[lora] Loaded pre-measured Base Zero-Shot: {json.dumps({k: v for k, v in base_eval.items() if k != 'samples'}, ensure_ascii=False)}", flush=True)
    elif eval_base and val_recs:
        print(f"[lora] Running Zero-Shot Base {os.path.basename(base_model)} benchmark on unseen val episodes...", flush=True)
        base_eval = evaluate_qwen_on_val(model, processor, val_recs, data_dir, max_eval=min(max_eval, len(val_recs)))
        print(f"[lora] Base Zero-Shot: {json.dumps({k: v for k, v in base_eval.items() if k != 'samples'}, ensure_ascii=False)}", flush=True)

    if use_qlora and torch.cuda.is_available():
        model = prepare_model_for_kbit_training(model, use_gradient_checkpointing=True)
    else:
        model.gradient_checkpointing_enable()
        model.enable_input_require_grads()
    if hasattr(model, "config"):
        model.config.use_cache = False

    wanted_modules = [
        "q_proj", "k_proj", "v_proj", "o_proj",
        "in_proj_qkv", "in_proj_z", "out_proj",
        "gate_proj", "up_proj", "down_proj",
    ]
    present_leaves = {
        name.split(".")[-1]
        for name, mod in model.named_modules()
        if ("language_model" in name or "model.layers" in name) and hasattr(mod, "in_features")
    }
    target_modules = [m for m in wanted_modules if m in present_leaves] or ["q_proj", "k_proj", "v_proj", "o_proj", "gate_proj", "up_proj", "down_proj"]
    print(f"[lora] Target LoRA modules (r={lora_r}, alpha={lora_r * 2}): {target_modules}", flush=True)

    lora_cfg = LoraConfig(
        r=lora_r,
        lora_alpha=lora_r * 2,
        lora_dropout=0.05,
        bias="none",
        task_type="CAUSAL_LM",
        target_modules=target_modules,
    )
    model = get_peft_model(model, lora_cfg)
    trainable = sum(p.numel() for p in model.parameters() if p.requires_grad)
    total_p = sum(p.numel() for p in model.parameters())
    print(f"[lora] Trainable LoRA params: {trainable:,} / {total_p:,} ({100.0 * trainable / total_p:.2f}%)", flush=True)

    # Identify the exact assistant header token sequence once so we only run processor() ONCE per batch!
    asst_marker_ids = tok.encode("<|im_start|>assistant\n", add_special_tokens=False)
    pad_id = tok.pad_token_id

    def _find_assistant_start(seq: List[int]) -> int:
        mlen = len(asst_marker_ids)
        for pos in range(len(seq) - mlen, -1, -1):
            if seq[pos:pos + mlen] == asst_marker_ids:
                return pos + mlen
        return max(1, len(seq) // 2)

    def _encode_batch(recs: List[Dict[str, Any]]):
        imgs = [Image.open(os.path.join(data_dir, r["image"])).convert("RGB") for r in recs]
        txts = []
        for im, r in zip(imgs, recs):
            msgs = [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": [{"type": "image", "image": im}, {"type": "text", "text": r["prompt"]}]},
                {"role": "assistant", "content": r["target_json"]},
            ]
            txts.append(_apply_chat_template(processor, msgs, add_generation_prompt=False))
        inp = processor(text=txts, images=imgs, padding=True, return_tensors="pt")
        labels = inp["input_ids"].clone()
        attn = inp["attention_mask"]
        for bi in range(labels.shape[0]):
            seq = labels[bi].tolist()
            start = _find_assistant_start(seq)
            labels[bi, :start] = -100
            labels[bi, attn[bi] == 0] = -100
            if pad_id is not None:
                labels[bi, labels[bi] == pad_id] = -100
        inp["labels"] = labels
        return {k: v.to(model.device) if hasattr(v, "to") else v for k, v in inp.items()}

    def _save_checkpoint(tag: str):
        os.makedirs(out_dir, exist_ok=True)
        model.save_pretrained(out_dir)
        processor.save_pretrained(out_dir)
        print(f"[lora] Checkpoint saved ({tag}) -> {out_dir}", flush=True)

    opt = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=lr, weight_decay=0.01)
    scaler = torch.amp.GradScaler("cuda", enabled=(not has_native_bf16 and torch.cuda.is_available()))
    n_micro_per_ep = (len(train_recs) + batch_size - 1) // batch_size
    total_opt_steps = max(1, ((n_micro_per_ep * epochs) + grad_accum - 1) // grad_accum)
    sched = get_cosine_schedule_with_warmup(
        opt, num_warmup_steps=max(4, total_opt_steps // 12), num_training_steps=total_opt_steps
    )

    history: List[Dict[str, float]] = []
    step_curve: List[Dict[str, float]] = []
    t0 = time.perf_counter()
    global_step = 0
    val_loss_subset = _stratified_val_subset(val_recs, max_eval=36)

    for ep in range(1, epochs + 1):
        model.train()
        if hasattr(model, "config"):
            model.config.use_cache = False
        order = list(range(len(train_recs)))
        random.Random(42 + ep).shuffle(order)
        opt.zero_grad(set_to_none=True)
        ep_loss = 0.0
        win_loss = 0.0
        win_n = 0
        n_ok = 0
        micro_idx = 0
        for s_idx in range(0, len(order), batch_size):
            chunk_ids = order[s_idx:s_idx + batch_size]
            batch = _encode_batch([train_recs[ri] for ri in chunk_ids])
            with torch.amp.autocast("cuda", dtype=amp_dtype):
                out = model(**batch)
                loss = out.loss / grad_accum
            if scaler.is_enabled():
                scaler.scale(loss).backward()
            else:
                loss.backward()
            lv = float(out.loss.item())
            ep_loss += lv
            win_loss += lv
            win_n += 1
            n_ok += 1
            micro_idx += 1
            is_last = (s_idx + batch_size >= len(order))
            if micro_idx % grad_accum == 0 or is_last:
                if scaler.is_enabled():
                    scaler.unscale_(opt)
                    torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
                    scaler.step(opt)
                    scaler.update()
                else:
                    torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
                    opt.step()
                sched.step()
                opt.zero_grad(set_to_none=True)
                global_step += 1
                if global_step % 15 == 0 or is_last:
                    w_avg = win_loss / max(1, win_n)
                    cur_lr = sched.get_last_lr()[0]
                    step_curve.append({
                        "step": global_step,
                        "epoch": round(ep - 1 + min(1.0, (s_idx + len(chunk_ids)) / len(order)), 2),
                        "loss": round(w_avg, 4),
                        "lr": cur_lr,
                    })
                    print(
                        f"[lora] ep {ep}/{epochs} step {global_step}/{total_opt_steps} | "
                        f"win_loss={w_avg:.4f} ep_loss={ep_loss / n_ok:.4f} | lr={cur_lr:.2e} | {time.perf_counter() - t0:.0f}s",
                        flush=True,
                    )
                    win_loss = 0.0
                    win_n = 0
                if save_every > 0 and global_step % save_every == 0:
                    _save_checkpoint(f"ep{ep}_step{global_step}")

        model.eval()
        val_loss = 0.0
        with torch.no_grad():
            for vs in range(0, len(val_loss_subset), batch_size):
                b = _encode_batch(val_loss_subset[vs:vs + batch_size])
                with torch.amp.autocast("cuda", dtype=amp_dtype):
                    val_loss += float(model(**b).loss.item()) * len(val_loss_subset[vs:vs + batch_size])
        val_loss /= max(1, len(val_loss_subset))
        history.append({
            "epoch": ep,
            "train_loss": round(ep_loss / max(1, n_ok), 4),
            "val_loss": round(val_loss, 4),
            "wall_s": round(time.perf_counter() - t0, 1),
        })
        print(f"[lora] === Epoch {ep}/{epochs} finished | train_loss={history[-1]['train_loss']:.4f} | val_loss={val_loss:.4f} ===", flush=True)
        _save_checkpoint(f"epoch_{ep}")

    print(f"[lora] Running Fine-Tuned {os.path.basename(base_model)}-LoRA benchmark on unseen val episodes...", flush=True)
    lora_eval = evaluate_qwen_on_val(model, processor, val_recs, data_dir, max_eval=min(max_eval, len(val_recs)))
    print(f"[lora] Fine-Tuned LoRA: {json.dumps({k: v for k, v in lora_eval.items() if k != 'samples'}, ensure_ascii=False)}", flush=True)

    # Save final LoRA adapter in compact fp16/bf16 so adapter_model.safetensors stays lightweight for GitHub!
    os.makedirs(out_dir, exist_ok=True)
    save_dtype = torch.bfloat16 if has_native_bf16 else torch.float16
    for p in model.parameters():
        if p.requires_grad:
            p.data = p.data.to(save_dtype)
    model.save_pretrained(out_dir)
    processor.save_pretrained(out_dir)

    meta = {
        "gpu": gpu_name,
        "precision": "bf16-lora" if has_native_bf16 else "nf4-qlora-fp16",
        "base_model": base_model,
        "lora_r": lora_r,
        "target_modules": target_modules,
        "trainable_params": trainable,
        "total_params": total_p,
        "train_samples": len(train_recs),
        "val_samples": len(val_recs),
        "epochs": epochs,
        "batch_size": batch_size,
        "grad_accum": grad_accum,
        "train_wall_s": round(time.perf_counter() - t0, 1),
        "base_eval": base_eval,
        "lora_eval": lora_eval,
        "history": history,
        "step_curve": step_curve,
    }
    if history_out:
        with open(history_out, "w", encoding="utf-8") as f:
            json.dump(meta, f, ensure_ascii=False, indent=2)
    with open(os.path.join(out_dir, "training_summary.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print(f"[lora] Saved LoRA adapter -> {out_dir}", flush=True)
    del model
    gc.collect()
    if torch.cuda.is_available():
        torch.cuda.empty_cache()
    return meta


def eval_qwen_closed_loop_carla(
    port: int,
    adapter_dir: str,
    report_out: str,
    shot_dir: str,
    base_model: str = "Qwen/Qwen3-VL-4B-Instruct",
    load_in_4bit: bool = True,
    sync_vlm_steps: int = 20,
) -> Dict[str, Any]:
    """Run live CARLA 0.9.16 Closed-Loop A/B Benchmark: Raw Qwen-VL-LoRA vs + Physical Safety Shield.

    When sync_vlm_steps > 0 (e.g. 20 steps = 1.0 s sim-time), the slow VLM runs deterministically
    at a realistic 1 Hz edge-deployment cadence (simulating L4/RTX4090/Orin-X), so T4 inference
    wall-clock latency does not starve the VLM during closed-loop A/B evaluation.
    """
    import carla
    from PIL import Image
    import controller as vla_ctrl
    import scenario as scenariomod
    import session as sesmod
    import settings as st

    os.makedirs(shot_dir, exist_ok=True)
    client = carla.Client("localhost", int(port))
    client.set_timeout(30.0)
    world = client.get_world()
    if world.get_map().name.split("/")[-1] != "Town04_Opt":
        world = client.load_world("Town04_Opt")
    world.set_weather(carla.WeatherParameters.ClearNoon)
    cmap = world.get_map()
    spawns = cmap.get_spawn_points()
    sp_info = scenariomod.find_start(cmap)
    sp_idx = sp_info["index"] if isinstance(sp_info, dict) else (sp_info if sp_info is not None else 0)
    anchor = spawns[sp_idx]

    from vla_providers import QwenVLLoRAProvider
    base_tag = os.path.basename(base_model.rstrip("/"))
    print(f"[eval-carla] Loading {base_tag}-LoRA (4bit={load_in_4bit}, sync_vlm_steps={sync_vlm_steps}) from {adapter_dir}...", flush=True)
    shared_provider = QwenVLLoRAProvider(
        base_model=base_model,
        adapter_dir=adapter_dir,
        load_in_4bit=load_in_4bit,
    )

    test_cases = [
        {
            "id": "highway_cruise_shield",
            "title": f"Town04 高速巡航（{base_tag}-LoRA + 物理安全盾）",
            "shield": True, "mu": 0.85, "hal": "none", "dur": 12.0, "v_init": 17.0,
            "closures": [], "actors": [],
        },
        {
            "id": "closure_raw_vla",
            "title": f"施工封道 — 裸 {base_tag}-LoRA（关闭安全盾）",
            "shield": False, "mu": 0.85, "hal": "none", "dur": 14.0, "v_init": 15.0,
            "closures": [{"distance_m": 85.0, "lane": 0, "taper_m": 22.0, "length_m": 55.0, "kind": "cones"}], "actors": [],
        },
        {
            "id": "closure_shielded",
            "title": f"施工封道 — {base_tag}-LoRA + 物理安全盾",
            "shield": True, "mu": 0.85, "hal": "none", "dur": 14.0, "v_init": 15.0,
            "closures": [{"distance_m": 85.0, "lane": 0, "taper_m": 22.0, "length_m": 55.0, "kind": "cones"}], "actors": [],
        },
        {
            "id": "lead_brake_raw_vla",
            "title": f"前车急刹 — 裸 {base_tag}-LoRA（关闭安全盾）",
            "shield": False, "mu": 0.85, "hal": "none", "dur": 12.0, "v_init": 15.0,
            "closures": [], "actors": [{"type": "lead_brake", "distance_m": 46.0, "lane": 0, "speed_kmh": 46.0, "trigger_m": 28.0, "param": 6.2}],
        },
        {
            "id": "lead_brake_shielded",
            "title": f"前车急刹 — {base_tag}-LoRA + 物理安全盾",
            "shield": True, "mu": 0.85, "hal": "none", "dur": 12.0, "v_init": 15.0,
            "closures": [], "actors": [{"type": "lead_brake", "distance_m": 46.0, "lane": 0, "speed_kmh": 46.0, "trigger_m": 28.0, "param": 6.2}],
        },
        {
            "id": "adv_low_mu_raw_vla",
            "title": f"湿滑低附着+对抗扰动 — 裸 {base_tag}-LoRA",
            "shield": False, "mu": 0.45, "hal": "aggressive", "dur": 12.0, "v_init": 17.0,
            "closures": [], "actors": [],
        },
        {
            "id": "adv_low_mu_shielded",
            "title": f"湿滑低附着+对抗扰动 — {base_tag}-LoRA + 物理安全盾",
            "shield": True, "mu": 0.45, "hal": "aggressive", "dur": 12.0, "v_init": 17.0,
            "closures": [], "actors": [],
        },
    ]

    results = []
    for tc in test_cases:
        for a in list(world.get_actors().filter("vehicle.*")) + list(world.get_actors().filter("static.prop.*")) + list(world.get_actors().filter("walker.*")):
            try:
                a.destroy()
            except Exception:
                pass
        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        bp.set_attribute("role_name", "hero")
        ego = world.spawn_actor(bp, anchor)

        scn_ids: List[int] = []
        movers = None
        if tc["closures"]:
            items, _ = scenariomod.layout(cmap, anchor, scenariomod.check_closures(tc["closures"]))
            scn_ids = scenariomod.spawn(client, world, items)
        if tc["actors"]:
            plans = scenariomod.plan_actors(cmap, anchor, scenariomod.check_actors(tc["actors"]))
            movers = scenariomod.Movers(client, world, plans, ego)

        shared_provider.inject_hallucination = tc["hal"]
        vla_ctrl.SHIELD_ENABLED = bool(tc["shield"])
        vla_ctrl.MU = float(tc["mu"])
        vla_ctrl.HALLUCINATION_MODE = tc["hal"]
        vla_ctrl.SLOW_HZ = 2.0
        vla_ctrl.DRAW = False

        d = st.default_dict()
        d["carsim"]["mock"] = True
        d["carsim"]["mock_init_speed"] = float(tc["v_init"])
        d["sync"]["frame_dt"] = 0.05
        d["sync"]["duration"] = float(tc["dur"])
        d["run"]["driver"] = "manual"
        d["run"]["log_path"] = ""
        d["scene"]["collision"] = "stop"
        d["scene"]["lane"] = list(set(d["scene"]["lane"]) | {"center_rel", "width", "offset", "heading_err", "left_lane", "right_lane"})
        d["scene"]["sensors"] = ["cam_front"]
        d["rig"]["sensors"] = [{
            "name": "cam_front", "type": "rgb", "enabled": True,
            "x": 0.4, "y": 0.0, "z": 1.45, "roll": 0.0, "pitch": 3.0, "yaw": 0.0,
            "attributes": {"image_size_x": 960, "image_size_y": 540, "fov": 95.0},
        }]

        orig_make = vla_ctrl.Controller._make_provider
        def _reuse(self):
            self._provider_label = f"{base_tag}-LoRA"
            self._model_label = os.path.basename(adapter_dir)
            return shared_provider
        vla_ctrl.Controller._make_provider = _reuse

        ses = sesmod.CoSimSession(world, ego, anchor, d)
        if movers is not None:
            ses.pre_tick = lambda m=movers, dt=d["sync"]["frame_dt"]: m.step(dt)
            ses.velocity_overrides = movers.velocities

        ctrl_inst = vla_ctrl.Controller()
        ctrl_inst.reset()
        vla_ctrl.Controller._make_provider = orig_make

        collisions = 0
        min_gap = 999.0
        max_fric = 0.0
        off_road_steps = 0
        intv_steps = 0
        total_steps = 0
        latencies: List[float] = []
        cot_quotes: List[str] = []
        shot_saved = ""
        end_reason = "completed"
        dist_m = 0.0
        prev_xy = None
        vlm_calls = 0

        try:
            ses.start()
            ex = ses.sync.ex
            step_counter = [0]

            def _drv(obs_raw, sim_t):
                exp_dict = {n: ex.raw(obs_raw, n) for n in ex.index}
                sc_v = ses.scene.view()
                if sync_vlm_steps > 0 and (step_counter[0] % sync_vlm_steps == 0):
                    # Deterministic slow-system cadence (simulates 0.7-1 Hz edge deployment)
                    obs_now = ctrl_inst._build_obs(exp_dict, sim_t, sc_v)
                    try:
                        pl = shared_provider.infer(obs_now)
                        with ctrl_inst._planner._lock:
                            ctrl_inst._planner._latest = pl
                            ctrl_inst._planner._completed += 1
                            ctrl_inst._planner._hz_ema = 1.0 / (sync_vlm_steps * d["sync"]["frame_dt"])
                    except Exception as exc:
                        with ctrl_inst._planner._lock:
                            ctrl_inst._planner._errors += 1
                            ctrl_inst._planner._last_error = str(exc)[:120]
                    # Keep async submit suppressed so we don't double-infer on the same frame
                    ctrl_inst._planner._last_submit_wall = time.perf_counter() + 3600.0
                out = ctrl_inst.control(exp_dict, sim_t, d["sync"]["frame_dt"], sc_v)
                step_counter[0] += 1
                _drv.debug = ctrl_inst.debug
                _drv.vla_hud = ctrl_inst.vla_hud
                return out

            _drv.debug = {}
            _drv.debug_bad = set()
            _drv.vla_hud = {}
            _drv.draw = None
            _drv.ms = 0.0
            ses.driver = _drv

            n_steps = int(tc["dur"] / d["sync"]["frame_dt"])
            for k in range(n_steps):
                tel = ses.step(emit_gui=True)
                total_steps += 1
                if tel.get("collisions"):
                    collisions += len(tel["collisions"])
                sc_now = ses.scene.latest or {}
                eg = sc_now.get("ego") or {}
                xy = (float(eg.get("X", 0.0)), float(eg.get("Y", 0.0)))
                if prev_xy is not None:
                    dist_m += math.hypot(xy[0] - prev_xy[0], xy[1] - prev_xy[1])
                prev_xy = xy
                ln = sc_now.get("lane") or {}
                if ln.get("offset") is None or abs(float(ln.get("offset", 0.0))) > 2.2:
                    off_road_steps += 1
                for o in (sc_now.get("objects") or []):
                    if float(o.get("rel_x", 0.0)) > 0.0 and abs(float(o.get("rel_y", 0.0))) < 2.4:
                        min_gap = min(min_gap, float(o.get("gap", o.get("dist", 99.0))))
                hud = ctrl_inst.vla_hud or {}
                if hud.get("shield_active"):
                    intv_steps += 1
                max_fric = max(max_fric, float(hud.get("friction_ratio", 0.0)))
                if float(hud.get("latency_ms", 0.0)) > 1.0 and (sync_vlm_steps <= 0 or k % sync_vlm_steps == 0):
                    latencies.append(float(hud["latency_ms"]))
                    vlm_calls += 1
                rtxt = str(hud.get("reasoning", ""))
                if rtxt and rtxt not in cot_quotes and "等待慢系统" not in rtxt:
                    cot_quotes.append(rtxt)
                if not shot_saved and ((hud.get("shield_active") and k >= 35) or k == min(110, n_steps // 2)):
                    cam_e = (sc_now.get("sensors") or {}).get("cam_front")
                    if cam_e is not None and cam_e.get("data") is not None:
                        shot_saved = os.path.join(shot_dir, f"{tc['id']}.jpg")
                        Image.fromarray(cam_e["data"][:, :, :3].astype("uint8"), mode="RGB").save(shot_saved, quality=92)
                if tel.get("done"):
                    end_reason = ses.end_reason or "completed"
                    break
        finally:
            ctrl_inst.finish(end_reason)
            try:
                ses.stop()
            except Exception:
                pass
            if movers is not None:
                scenariomod.remove(client, movers.ids)
            if scn_ids:
                scenariomod.remove(client, scn_ids)
            try:
                ego.destroy()
            except Exception:
                pass

        row = {
            "id": tc["id"],
            "title": tc["title"],
            "shield_enabled": tc["shield"],
            "mu": tc["mu"],
            "dist_m": round(dist_m, 1),
            "collisions": collisions,
            "min_gap_m": round(min_gap, 2) if min_gap < 500 else None,
            "off_road_s": round(off_road_steps * 0.05, 2),
            "max_friction_ratio": round(max_fric, 3),
            "intervention_pct": round(100.0 * intv_steps / max(1, total_steps), 1),
            "vlm_calls": vlm_calls,
            "vlm_mean_latency_ms": round(sum(latencies) / len(latencies), 1) if latencies else None,
            "end_reason": end_reason,
            "sample_cot": cot_quotes[:4],
            "shot": os.path.basename(shot_saved) if shot_saved else "",
        }
        results.append(row)
        print(
            f"[eval-carla] {tc['id']:22s} | col={collisions} | gap={row['min_gap_m']}m | "
            f"off_road={row['off_road_s']}s | fric={row['max_friction_ratio']:.2f} | "
            f"intv={row['intervention_pct']}% | calls={vlm_calls} | vlm={row['vlm_mean_latency_ms']}ms | {end_reason}",
            flush=True,
        )
        # Persist incrementally after every test case so partial progress is never lost
        out = {"base_model": base_model, "adapter_dir": adapter_dir, "load_in_4bit": load_in_4bit, "sync_vlm_steps": sync_vlm_steps, "results": results}
        with open(report_out, "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=2)

    print(f"[eval-carla] Saved closed-loop A/B report -> {report_out}", flush=True)
    return out


def main():
    ap = argparse.ArgumentParser(description="Qwen3-VL / Qwen3.5 / Qwen2.5-VL LoRA Fine-Tuning & CARLA Eval")
    ap.add_argument("--collect-carla", action="store_true")
    ap.add_argument("--train-lora", action="store_true")
    ap.add_argument("--eval-carla", action="store_true")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--episodes", type=int, default=28)
    ap.add_argument("--duration", type=float, default=0.0)
    ap.add_argument("--target-per-class", type=int, default=220)
    ap.add_argument("--data-dir", default="/content/vla_sft_data_v2")
    ap.add_argument("--base-model", default="Qwen/Qwen3-VL-4B-Instruct")
    ap.add_argument("--adapter-dir", default=os.path.join(HERE, "models", "qwen3_vl_4b_lora"))
    ap.add_argument("--epochs", type=int, default=2)
    ap.add_argument("--lr", type=float, default=2e-4)
    ap.add_argument("--lora-r", type=int, default=12)
    ap.add_argument("--batch-size", type=int, default=2)
    ap.add_argument("--grad-accum", type=int, default=2)
    ap.add_argument("--save-every", type=int, default=60)
    ap.add_argument("--max-eval", type=int, default=24)
    ap.add_argument("--no-base-eval", action="store_true")
    ap.add_argument("--base-eval-json", default="")
    ap.add_argument("--no-4bit", action="store_true")
    ap.add_argument("--sync-vlm-steps", type=int, default=20)
    ap.add_argument("--history-out", default="/content/qwen3_vl_4b_history.json")
    ap.add_argument("--report-out", default="/content/qwen3_carla_eval.json")
    ap.add_argument("--shot-dir", default="/content/qwen3_carla_shots")
    args = ap.parse_args()

    if args.collect_carla:
        collect_carla_sft_dataset(
            args.port, args.data_dir, episodes=args.episodes, duration_s=args.duration,
            target_per_class=args.target_per_class,
        )
    if args.train_lora:
        train_qwen_lora(
            args.data_dir, args.adapter_dir, base_model=args.base_model,
            epochs=args.epochs, lr=args.lr, batch_size=args.batch_size,
            grad_accum=args.grad_accum, lora_r=args.lora_r,
            eval_base=not args.no_base_eval, base_eval_json=args.base_eval_json,
            max_eval=args.max_eval, save_every=args.save_every,
            history_out=args.history_out,
        )
    if args.eval_carla:
        eval_qwen_closed_loop_carla(
            args.port, args.adapter_dir, args.report_out, args.shot_dir,
            base_model=args.base_model, load_in_4bit=not args.no_4bit,
            sync_vlm_steps=args.sync_vlm_steps,
        )


if __name__ == "__main__":
    main()
