"""Cloud/GPU Training, CARLA Visual Data Collection & Closed-Loop A/B Benchmark CLI for VLA+Shield.

Usage (on Colab L4 GPU or local NVIDIA GPU):
    # 1. Collect real CARLA 0.9.16 front-RGB + mission-prompt + expert-trajectory dataset
    python vla_train.py --collect-carla --port 2000 --out vla_carla_data.npz --episodes 14

    # 2. Train VLADrivingNet with mixed-precision + vision augmentation + modality dropout
    python vla_train.py --train --data vla_carla_data.npz --out models/vla_policy.pt --epochs 35

    # 3. Closed-loop A/B evaluation in CARLA 0.9.16 (Raw VLA vs VLA + Physical Safety Shield)
    python vla_train.py --eval-carla --port 2000 --ckpt models/vla_policy.pt --report vla_eval.json
"""

import argparse
import json
import math
import os
import random
import sys
import time
from typing import Any, Dict, List, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
BRIDGE = os.path.abspath(os.path.join(HERE, "..", ".."))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
if BRIDGE not in sys.path:
    sys.path.insert(0, BRIDGE)

import numpy as np  # noqa: E402
from vla_net import (  # noqa: E402
    IMG_H, IMG_W, INTENT_CLASSES, INTENT_TO_IDX, N_WAYPOINTS, RISK_TO_IDX,
    STATE_DIM, WAYPOINT_X_ANCHORS, extract_state_vector, tokenize_mission,
)
from vla_types import SE2Pose, VLAObservation, wrap_angle  # noqa: E402


MISSIONS_BY_INTENT = {
    "cruise": [
        "安全高效沿车道居中巡航",
        "保持当前车道稳定高速行驶",
        "Keep centered in current lane and cruise smoothly",
    ],
    "lane_change_left": [
        "前方施工或慢车，向左换道绕行避障",
        "遇到前方障碍物，安全向左侧车道变道",
        "Avoid ahead obstacle by changing lane to the left",
    ],
    "lane_change_right": [
        "避障完成后安全向右变道回归车道",
        "右侧畅通，平稳向右变道绕开障碍",
        "Merge smoothly to the right lane",
    ],
    "follow": [
        "前方车流较慢，保持安全时距减速跟车",
        "邻道受阻，平稳减速跟车行驶",
        "Follow lead vehicle safely with comfortable headway",
    ],
    "brake": [
        "前方突发近距危险，立即强力制动避险",
        "Emergency brake for close obstacle ahead",
    ],
    "stop": [
        "前方红灯或完全封道，平稳减速停车",
        "Stop smoothly before stop line or obstacle",
    ],
}


def resize_rgb_np(arr: np.ndarray, h: int = IMG_H, w: int = IMG_W) -> np.ndarray:
    """Resize HxWx3 uint8 RGB numpy array to (h, w, 3) uint8 via Pillow."""
    from PIL import Image
    im = Image.fromarray(arr[:, :, :3].astype(np.uint8), mode="RGB")
    im = im.resize((w, h), Image.Resampling.BILINEAR)
    return np.asarray(im, dtype=np.uint8)


def _future_ego_waypoints(
    poses: List[SE2Pose],
    idx: int,
    n_wps: int = N_WAYPOINTS,
    x_anchors: List[float] = WAYPOINT_X_ANCHORS,
) -> np.ndarray:
    """Compute ground-truth ego-frame future waypoints from recorded episode trajectory."""
    p0 = poses[idx]
    c0, s0 = math.cos(p0.yaw_rad), math.sin(p0.yaw_rad)
    # Collect forward trajectory in ego frame at idx
    local_pts: List[Tuple[float, float]] = []
    for j in range(idx + 1, min(len(poses), idx + 120)):
        dx = poses[j].x - p0.x
        dy = poses[j].y - p0.y
        lx = c0 * dx + s0 * dy
        ly = -s0 * dx + c0 * dy
        if lx > 0.2:
            local_pts.append((lx, ly))
    wps = np.zeros((n_wps, 2), dtype=np.float32)
    for k, ax in enumerate(x_anchors):
        if not local_pts:
            wps[k] = [ax, 0.0]
        elif ax >= local_pts[-1][0]:
            # Extrapolate cleanly from last two points if near episode end
            if len(local_pts) >= 2:
                x1, y1 = local_pts[-2]
                x2, y2 = local_pts[-1]
                slope = (y2 - y1) / max(0.5, x2 - x1)
                wps[k] = [ax, max(-10.0, min(10.0, y2 + slope * (ax - x2)))]
            else:
                wps[k] = [ax, local_pts[-1][1]]
        else:
            # Linear interpolation by forward x
            best_j = 0
            while best_j + 1 < len(local_pts) and local_pts[best_j + 1][0] < ax:
                best_j += 1
            x1, y1 = local_pts[best_j]
            x2, y2 = local_pts[min(len(local_pts) - 1, best_j + 1)]
            t = 0.0 if abs(x2 - x1) < 1e-4 else max(0.0, min(1.0, (ax - x1) / (x2 - x1)))
            wps[k] = [ax, y1 + t * (y2 - y1)]
    return wps


def collect_carla_dataset(
    port: int,
    out_path: str,
    episodes: int = 12,
    duration_s: float = 24.0,
    seed: int = 42,
) -> Dict[str, Any]:
    """Collect real CARLA 0.9.16 RGB + language + expert trajectory demonstrations."""
    import carla
    import rig as rigmod
    import scenario as scenariomod
    import session as sesmod
    import settings as st

    rng = random.Random(seed)
    client = carla.Client("localhost", int(port))
    client.set_timeout(30.0)

    # Diverse scenario mix across Town04 highway (closures, slow car, brake, clear) & Town10HD urban curves
    scenario_specs = [
        ("Town04_Opt", "ClearNoon", "none", None, 20.0, "controllers/lane_change_avoid.py"),
        ("Town04_Opt", "CloudyNoon", "close_own", None, 19.0, "controllers/lane_change_avoid.py"),
        ("Town04_Opt", "WetNoon", "close_left", None, 20.0, "controllers/lane_change_avoid.py"),
        ("Town04_Opt", "SoftRainNoon", "two_closures", None, 18.0, "controllers/lane_change_avoid.py"),
        ("Town04_Opt", "ClearSunset", "only_left", None, 18.0, "controllers/lane_change_avoid.py"),
        ("Town04_Opt", "ClearNoon", "none", {"kind": "slow", "dist": 65.0, "lane": 0, "speed_kmh": 34.0}, 18.0, "controllers/lane_change_avoid.py"),
        ("Town04_Opt", "CloudyNoon", "none", {"kind": "brake", "dist": 60.0, "lane": 0, "speed_kmh": 48.0, "trigger_dist": 28.0}, 15.0, "controllers/scene_controller.py"),
        ("Town04_Opt", "WetSunset", "close_own", None, 17.0, "controllers/lane_change_avoid.py"),
        ("Town10HD_Opt", "ClearNoon", "none", None, 12.0, "controllers/path_follower.py"),
        ("Town10HD_Opt", "WetNoon", "none", None, 11.0, "controllers/path_follower.py"),
        ("Town10HD_Opt", "CloudySunset", "none", None, 13.0, "controllers/path_follower.py"),
        ("Town04_Opt", "ClearNoon", "two_closures", None, 19.0, "controllers/lane_change_avoid.py"),
    ]

    imgs_all, states_all, txts_all, wps_all, spds_all, intents_all, risks_all = [], [], [], [], [], [], []
    ep_stats = []
    cur_map = None

    for ep_i in range(episodes):
        mname, wname, preset, dyn_act, v_init, ctrl_rel = scenario_specs[ep_i % len(scenario_specs)]
        world = client.get_world()
        loaded = world.get_map().name.split("/")[-1]
        if loaded != mname and cur_map != mname:
            try:
                world = client.load_world(mname)
                cur_map = mname
            except Exception:
                world = client.get_world()
                mname = world.get_map().name.split("/")[-1]
        if hasattr(carla.WeatherParameters, wname):
            world.set_weather(getattr(carla.WeatherParameters, wname))

        # Clean up any leftover vehicles/props
        for a in list(world.get_actors().filter("vehicle.*")) + list(world.get_actors().filter("static.prop.*")):
            try:
                a.destroy()
            except Exception:
                pass

        spawns = world.get_map().get_spawn_points()
        if mname.startswith("Town04"):
            sp_idx = scenariomod.highway_spawn(world)
            if sp_idx is None:
                sp_idx = ep_i % len(spawns)
        else:
            sp_idx = (ep_i * 7 + 3) % len(spawns)
        anchor = spawns[sp_idx]

        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        bp.set_attribute("role_name", "hero")
        ego = world.spawn_actor(bp, anchor)

        d = st.default_dict()
        d["carsim"]["mock"] = True
        d["carsim"]["mock_init_speed"] = float(v_init)
        d["sync"]["frame_dt"] = 0.05
        d["sync"]["duration"] = float(duration_s)
        d["run"]["driver"] = "custom"
        d["run"]["controller"]["path"] = os.path.join(BRIDGE, ctrl_rel)
        d["run"]["controller"]["entry"] = "Controller"
        d["run"]["log_path"] = ""
        d["scene"]["collision"] = "stop"
        d["scene"]["lane"] = list(set(d["scene"]["lane"]) | {"center_rel", "width", "offset", "heading_err", "left_lane", "right_lane", "light_state", "light_dist"})
        d["scene"]["sensors"] = ["cam_front"]
        d["rig"]["sensors"] = [{
            "name": "cam_front", "type": "camera_rgb", "enabled": True,
            "x": 1.5, "y": 0.0, "z": 1.45, "roll": 0.0, "pitch": -3.0, "yaw": 0.0,
            "width": 320, "height": 192, "fov": 95.0,
        }]

        # Spawn closures / dynamic actors if configured
        scn_actors = []
        dyn_mgr = None
        if preset != "none" and mname.startswith("Town04"):
            closures = scenariomod.PRESETS[preset]["closures"]
            scn_actors, _ = scenariomod.spawn_closures(world, anchor, closures)
        if dyn_act is not None and mname.startswith("Town04"):
            dyn_mgr = scenariomod.DynamicActors(world, anchor, [dyn_act], d["sync"]["frame_dt"])

        ses = sesmod.CoSimSession(world, ego, anchor, d)
        if dyn_mgr is not None:
            ses.pre_tick = lambda: dyn_mgr.tick(ego.get_transform())
        ep_imgs, ep_states, ep_poses, ep_spds, ep_intents, ep_risks = [], [], [], [], [], []
        try:
            ses.start()
            n_steps = int(duration_s / d["sync"]["frame_dt"])
            for k in range(n_steps):
                tel = ses.step(emit_gui=False)
                sc = ses.scene.latest if ses.scene is not None else None
                if sc is None:
                    break
                cam_entry = (sc.get("sensors") or {}).get("cam_front")
                if cam_entry is None or cam_entry.get("data") is None:
                    continue
                if k % 2 != 0:  # sample at 10 Hz for crisp temporal diversity
                    if tel.get("done"):
                        break
                    continue
                eg = sc.get("ego") or {}
                ln = sc.get("lane") or {}
                pose = SE2Pose(float(eg.get("X", 0.0)), float(eg.get("Y", 0.0)), math.radians(float(eg.get("Yaw", 0.0))))
                v_ms = float(tel.get("speed_kmh", 0.0)) / 3.6
                obs = VLAObservation(
                    sim_t=float(tel.get("t", 0.0)), wall_t=0.0, pose=pose, speed_ms=v_ms,
                    yaw_rate_rads=0.0,
                    lane_width=float(ln.get("width", 3.5)),
                    lane_offset=float(ln.get("offset", 0.0)),
                    heading_err_rad=math.radians(float(ln.get("heading_err", 0.0))),
                    has_left_lane=bool(ln.get("left_lane")),
                    has_right_lane=bool(ln.get("right_lane")),
                    light_state=str(ln.get("light_state") or "none").lower(),
                    light_dist=ln.get("light_dist"),
                    center_rel=[(float(p[0]), float(p[1])) for p in (ln.get("center_rel") or [])],
                    objects=list(sc.get("objects") or []),
                )
                ep_imgs.append(resize_rgb_np(cam_entry["data"]))
                ep_states.append(extract_state_vector(obs))
                ep_poses.append(pose)
                ep_spds.append(float(tel.get("speed_kmh", 0.0)))

                # Infer ground-truth tactical intent & risk from lane/obstacle/speed context
                near_gap = min((float(o.get("gap", 99.0)) for o in obs.objects
                                if float(o.get("rel_x", 0.0)) > 0.5 and abs(float(o.get("rel_y", 0.0))) < 2.0), default=99.0)
                act_u = tel.get("action") or [0.0, 0.0, 0.0]
                sw = float(act_u[2]) if len(act_u) > 2 else 0.0
                brk = float(act_u[1]) if len(act_u) > 1 else 0.0
                if v_ms < 2.5 and (near_gap < 15.0 or obs.light_state in ("red", "yellow")):
                    it_name, rk_name = "stop", "high"
                elif brk > 0.45 or near_gap < 12.0:
                    it_name, rk_name = "brake", "high"
                elif sw > 22.0 and near_gap < 40.0:
                    it_name, rk_name = "lane_change_left", "medium"
                elif sw < -22.0 and abs(obs.lane_offset) > 0.6:
                    it_name, rk_name = "lane_change_right", "medium"
                elif near_gap < 30.0:
                    it_name, rk_name = "follow", "medium"
                else:
                    it_name, rk_name = "cruise", "low"
                ep_intents.append(INTENT_TO_IDX[it_name])
                ep_risks.append(RISK_TO_IDX[rk_name])
                if tel.get("done"):
                    break
        finally:
            try:
                ses.close()
            except Exception:
                pass
            if dyn_mgr is not None:
                try:
                    dyn_mgr.destroy()
                except Exception:
                    pass
            for a in scn_actors:
                try:
                    a.destroy()
                except Exception:
                    pass
            try:
                ego.destroy()
            except Exception:
                pass

        # Compute exact future ego-frame waypoints for each valid sample (drop tail 10 frames)
        usable = max(0, len(ep_poses) - 10)
        for i in range(usable):
            wps = _future_ego_waypoints(ep_poses, i)
            # Refine lane-change intent using actual ground-truth future lateral displacement
            y_far = float(wps[-1, 1])
            it_idx = ep_intents[i]
            if y_far > 1.6:
                it_idx = INTENT_TO_IDX["lane_change_left"]
            elif y_far < -1.6:
                it_idx = INTENT_TO_IDX["lane_change_right"]
            it_name = INTENT_CLASSES[it_idx]
            mission = rng.choice(MISSIONS_BY_INTENT[it_name])
            imgs_all.append(ep_imgs[i])
            states_all.append(ep_states[i])
            txts_all.append(tokenize_mission(mission))
            wps_all.append(wps)
            spds_all.append(ep_spds[min(len(ep_spds) - 1, i + 4)])  # 0.4s ahead target speed
            intents_all.append(it_idx)
            risks_all.append(ep_risks[i])

        ep_stats.append({"ep": ep_i, "map": mname, "weather": wname, "preset": preset, "samples": usable})
        print(f"[collect] ep {ep_i + 1}/{episodes} ({mname}, {wname}, {preset}): {usable} samples (total={len(imgs_all)})", flush=True)

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    np.savez_compressed(
        out_path,
        imgs=np.asarray(imgs_all, dtype=np.uint8),
        states=np.asarray(states_all, dtype=np.float32),
        txt_ids=np.asarray(txts_all, dtype=np.int64),
        waypoints=np.asarray(wps_all, dtype=np.float32),
        speeds=np.asarray(spds_all, dtype=np.float32),
        intents=np.asarray(intents_all, dtype=np.int64),
        risks=np.asarray(risks_all, dtype=np.int64),
    )
    summary = {"total_samples": len(imgs_all), "episodes": ep_stats, "out": out_path}
    print(f"[collect] Saved {len(imgs_all)} multimodal CARLA samples -> {out_path}", flush=True)
    return summary


def train_vla_model(
    data_path: str,
    out_ckpt: str,
    epochs: int = 35,
    batch_size: int = 64,
    lr: float = 1.2e-3,
    scene_dropout: float = 0.40,
    seed: int = 42,
    history_out: str = "",
) -> Dict[str, Any]:
    """Train VLADrivingNet on GPU (or CPU) with RGB augmentation & scene modality dropout."""
    import torch
    from vla_net import VLADrivingNet, compute_vla_loss

    torch.manual_seed(seed)
    np.random.seed(seed)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    use_amp = device.type == "cuda"

    d = np.load(data_path)
    N = len(d["imgs"])
    idx = np.random.permutation(N)
    n_val = max(1, int(round(0.15 * N)))
    val_idx, tr_idx = idx[:n_val], idx[n_val:]

    # Move compact dataset tensors directly to GPU if it fits (on L4 24 GB VRAM, 3000 frames is ~140 MB!)
    imgs = torch.from_numpy(d["imgs"]).permute(0, 3, 1, 2).contiguous()  # (N, 3, H, W) uint8
    states = torch.from_numpy(d["states"]).float()
    txt_ids = torch.from_numpy(d["txt_ids"]).long()
    wps = torch.from_numpy(d["waypoints"]).float()
    spds = torch.from_numpy(d["speeds"]).float()
    intents = torch.from_numpy(d["intents"]).long()
    risks = torch.from_numpy(d["risks"]).long()

    model = VLADrivingNet(d_model=160, n_heads=4, n_layers=2, dropout=0.08).to(device)
    n_params = sum(p.numel() for p in model.parameters())
    opt = torch.optim.AdamW(model.parameters(), lr=lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=max(1, epochs), eta_min=lr * 0.05)

    def _batch_img(b_idx, augment: bool):
        x = imgs[b_idx].to(device, non_blocking=True).float() / 127.5 - 1.0
        if augment:
            # Random brightness, contrast & slight sensor noise for Sim-to-Real visual robustness
            B = x.shape[0]
            gain = 0.85 + 0.30 * torch.rand((B, 1, 1, 1), device=device)
            bias = -0.10 + 0.20 * torch.rand((B, 1, 1, 1), device=device)
            x = (x * gain + bias + 0.02 * torch.randn_like(x)).clamp(-1.0, 1.0)
        return x

    best_val_ade = 1e9
    best_state = None
    history: List[Dict[str, float]] = []
    t_start = time.perf_counter()

    for ep in range(1, epochs + 1):
        model.train()
        perm = tr_idx[np.random.permutation(len(tr_idx))]
        tr_metrics = {"loss": 0.0, "ade_m": 0.0, "fde_m": 0.0, "speed_mae_kmh": 0.0, "intent_acc": 0.0}
        n_b = 0
        for s in range(0, len(perm), batch_size):
            b = perm[s:s + batch_size]
            xb = _batch_img(b, augment=True)
            tb = txt_ids[b].to(device, non_blocking=True)
            sb = states[b].to(device, non_blocking=True).clone()
            # Modality dropout on scene cues (dims 2..11) so RGB encoder learns true visual geometry!
            if scene_dropout > 0.0:
                drop_mask = (torch.rand((sb.shape[0], 1), device=device) < scene_dropout).float()
                sb[:, 2:] = sb[:, 2:] * (1.0 - drop_mask)
            wb = wps[b].to(device, non_blocking=True)
            vb = spds[b].to(device, non_blocking=True)
            ib = intents[b].to(device, non_blocking=True)
            rb = risks[b].to(device, non_blocking=True)

            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=use_amp):
                out = model(xb, tb, sb)
                loss, m = compute_vla_loss(out, wb, vb, ib, rb)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
            for k in tr_metrics:
                tr_metrics[k] += m[k]
            n_b += 1
        sched.step()
        for k in tr_metrics:
            tr_metrics[k] /= max(1, n_b)

        # Validation (both multimodal AND vision-only scene-dropped ADE!)
        model.eval()
        val_m = {"loss": 0.0, "ade_m": 0.0, "fde_m": 0.0, "speed_mae_kmh": 0.0, "intent_acc": 0.0, "vis_only_ade_m": 0.0}
        n_v = 0
        with torch.no_grad():
            for s in range(0, len(val_idx), batch_size):
                b = val_idx[s:s + batch_size]
                xb = _batch_img(b, augment=False)
                tb = txt_ids[b].to(device, non_blocking=True)
                sb = states[b].to(device, non_blocking=True)
                wb = wps[b].to(device, non_blocking=True)
                vb = spds[b].to(device, non_blocking=True)
                ib = intents[b].to(device, non_blocking=True)
                rb = risks[b].to(device, non_blocking=True)
                with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=use_amp):
                    out = model(xb, tb, sb)
                    _, m = compute_vla_loss(out, wb, vb, ib, rb)
                    sb_vis = sb.clone()
                    sb_vis[:, 2:] = 0.0
                    out_vis = model(xb, tb, sb_vis)
                    _, m_vis = compute_vla_loss(out_vis, wb, vb, ib, rb)
                for k in ("loss", "ade_m", "fde_m", "speed_mae_kmh", "intent_acc"):
                    val_m[k] += m[k]
                val_m["vis_only_ade_m"] += m_vis["ade_m"]
                n_v += 1
        for k in val_m:
            val_m[k] /= max(1, n_v)

        row = {
            "epoch": ep,
            "train_loss": round(tr_metrics["loss"], 4),
            "val_loss": round(val_m["loss"], 4),
            "train_ade_m": round(tr_metrics["ade_m"], 4),
            "val_ade_m": round(val_m["ade_m"], 4),
            "val_fde_m": round(val_m["fde_m"], 4),
            "val_vis_only_ade_m": round(val_m["vis_only_ade_m"], 4),
            "val_speed_mae_kmh": round(val_m["speed_mae_kmh"], 3),
            "val_intent_acc": round(val_m["intent_acc"], 4),
        }
        history.append(row)
        if val_m["ade_m"] < best_val_ade:
            best_val_ade = val_m["ade_m"]
            best_state = {k: v.detach().cpu() for k, v in model.state_dict().items()}
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            print(
                f"[train] ep {ep:02d}/{epochs} | loss {row['train_loss']:.3f}/{row['val_loss']:.3f} | "
                f"ADE {row['val_ade_m']:.3f}m (vis-only {row['val_vis_only_ade_m']:.3f}m) | "
                f"FDE {row['val_fde_m']:.3f}m | intent {row['val_intent_acc']*100:.1f}%",
                flush=True,
            )

    os.makedirs(os.path.dirname(os.path.abspath(out_ckpt)), exist_ok=True)
    meta = {
        "d_model": 160, "n_heads": 4, "n_layers": 2,
        "img_h": IMG_H, "img_w": IMG_W, "n_params": n_params,
        "train_samples": int(len(tr_idx)), "val_samples": int(len(val_idx)),
        "best_val_ade_m": round(best_val_ade, 4),
        "final_metrics": history[-1] if history else {},
        "train_wall_s": round(time.perf_counter() - t_start, 2),
        "device": str(device),
    }
    torch.save({"model_state": best_state, "meta": meta, "history": history}, out_ckpt)
    if history_out:
        with open(history_out, "w", encoding="utf-8") as f:
            json.dump({"meta": meta, "history": history}, f, ensure_ascii=False, indent=2)
    print(f"[train] Saved best VLADrivingNet ({n_params:,} params, ADE={best_val_ade:.3f}m) -> {out_ckpt}", flush=True)
    return {"meta": meta, "history": history}


def main():
    ap = argparse.ArgumentParser(description="CARLA VLA+Shield data collection & GPU training CLI")
    ap.add_argument("--collect-carla", action="store_true")
    ap.add_argument("--train", action="store_true")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--episodes", type=int, default=12)
    ap.add_argument("--duration", type=float, default=24.0)
    ap.add_argument("--data", default="/tmp/vla_carla_data.npz")
    ap.add_argument("--out", default=os.path.join(HERE, "models", "vla_policy.pt"))
    ap.add_argument("--epochs", type=int, default=35)
    ap.add_argument("--batch-size", type=int, default=64)
    ap.add_argument("--lr", type=float, default=1.2e-3)
    ap.add_argument("--history-out", default="")
    args = ap.parse_args()

    if args.collect_carla:
        collect_carla_dataset(args.port, args.data, episodes=args.episodes, duration_s=args.duration)
    if args.train:
        train_vla_model(args.data, args.out, epochs=args.epochs, batch_size=args.batch_size,
                        lr=args.lr, history_out=args.history_out)


if __name__ == "__main__":
    main()
