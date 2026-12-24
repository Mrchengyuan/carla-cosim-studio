"""异步双频 VLA / VLM 闭环驾驶 + 物理安全盾（Slow-Fast Dual-System）。

架构
    慢系统（1–5 Hz 后台异步线程，绝不阻塞控制循环）
        - "auto"      : 有 models/vla_policy.pt 且装有 PyTorch 时自动用本地训练 VLA，否则自动用 sim_vla
        - "local_vla" : 本地 PyTorch 端到端视觉-语言-动作神经网络（经 vla_train.py 在云端 L4 训练）
        - "openai"    : OpenAI / vLLM (Qwen2.5-VL / OpenVLA) / Ollama 多模态 REST 接口
        - "gemini"    : Google Gemini 多模态 REST 接口（gemini-2.5-flash / pro）
        - "sim_vla"   : 内置零依赖异步 VLA（带中文思维链 CoT 与幻觉压力测试注入模式）

    快系统（20 Hz 同步物理控制 + 安全盾）
        - SE(2) 自车运动补偿慢系统推理延迟（100–400 ms 高速仍稳定跟踪）
        - 控制障碍函数（CBF）：纵向防撞/红灯 CBF + 横向车道边界与避障 CBF + Kamm 轮胎摩擦圆约束
        - 慢系统超时看门狗（API 断连/卡顿自动平滑降级）

画线（CARLA 画面与底部“轨迹”页签）
    - 洋红细线：VLA 慢系统原始提议轨迹（已做 SE(2) 延迟补偿）
    - 亮绿粗线：物理安全盾投影后的实际安全执行轨迹（安全盾介入时高亮橙红）
    - 蓝色细线：参考车道中心线

界面 HUD 与曲线
    - 视口右上角实时浮窗展示 VLA 思维链（CoT）、意图、延迟、安全盾状态、CBF 裕度与修正量
    - 底部“曲线”页签（含 F9 纯曲线模式“VLA 安全盾分析”预设）实时绘制安全盾介入、CBF 裕度、摩擦圆利用率等指标
"""

import math
import os
import time
from typing import Any, Dict, List, Optional

from vla_providers import (
    AsyncSlowPlanner,
    GeminiProvider,
    LocalVLAProvider,
    OpenAICompatProvider,
    QwenVLLoRAProvider,
    SimVLAProvider,
    encode_camera_jpeg_b64,
)
from vla_safety import FastTrajectoryTracker, PhysicalSafetyShield
from vla_types import INTENT_LABELS, SE2Pose, VLAObservation

# ---- 界面“算法参数”面板可直接调整的大写常数 ----
FRAME_DT = 0.05                 # s，快系统控制周期（20 Hz）
OUTPUT = "carsim"               # "carsim"：[油门, 制动, 方向盘角]；"ax_delta"：[ax, 前轮转角]（Chrono 宝马）
VLM_PROVIDER = "auto"           # "auto" | "qwen_vl" | "local_vla" | "sim_vla" | "openai" | "gemini"
VLM_MODEL = "models/qwen3_vl_4b_lora"          # qwen_vl LoRA 目录 / local_vla 权重 / openai 或 gemini 模型名
QWEN_BASE_MODEL = "Qwen/Qwen3-VL-4B-Instruct"  # qwen_vl 预训练基座（兼容 Qwen3-VL-4B / Qwen3.5-4B / Qwen2.5-VL）
LOAD_IN_4BIT = True             # qwen_vl 与 CARLA 同卡共存时启用 4-bit NF4 量化省显存
VLM_BASE_URL = "https://api.openai.com/v1"  # openai 兼容服务地址（vLLM/Ollama 如 http://127.0.0.1:8000/v1）
VLM_API_KEY_ENV = "OPENAI_API_KEY"  # API Key 环境变量名（gemini 时自动用 GEMINI_API_KEY）
MISSION_PROMPT = "安全高效沿车道行驶，遇施工或慢车择机向左绕行"
CAMERA_SENSOR = "cam_front"     # 场景信息里勾选给算法的前视相机名（无相机时退化为纯场景语义模式）
SLOW_HZ = 3.0                   # Hz，慢系统异步推理频率上限
TARGET_KMH = 72.0               # km/h，期望巡航车速
SHIELD_ENABLED = True           # 是否启用物理安全盾（False 时用于 A/B 消融对比裸 VLA）
MU = 0.85                       # 路面附着系数 μ
FRICTION_USE = 0.82             # 轮胎摩擦圆利用率上限 η（sqrt(ax²+ay²) ≤ η·μg）
STALE_TIMEOUT_S = 1.5           # s，慢系统超时降级门限
SIM_VLA_LATENCY_MS = 160.0      # ms，sim_vla 模拟网络/大模型推理延迟
HALLUCINATION_MODE = "none"     # "none" | "ignore_obstacle" | "aggressive" | "lane_drift"（安全盾压测）
VISION_ONLY = False             # local_vla 下是否屏蔽场景标量仅用前视 RGB + 语言指令推理
DRAW = True                     # 是否在 CARLA 画面和“轨迹”页叠画 VLA 原始轨迹 vs 安全盾轨迹


_HERE = os.path.dirname(os.path.abspath(__file__))


def _to_ms(val: float, speed_unit: str) -> float:
    return val if speed_unit == "m/s" else val / 3.6


def _to_rad(val: float, angle_unit: str) -> float:
    return val if angle_unit == "rad" else math.radians(val)


def _resolve_model_path(path: str) -> str:
    if os.path.isabs(path):
        return path
    cand = os.path.join(_HERE, path)
    if os.path.exists(cand):
        return cand
    for fallback in ("models/qwen3_vl_4b_lora", "models/qwen35_4b_lora", "models/qwen25_vl_3b_lora", "models/vla_policy.pt"):
        fc = os.path.join(_HERE, fallback)
        if os.path.exists(fc):
            return fc
    return os.path.join(_HERE, "models", "vla_policy.pt")


class Controller:
    """Slow-Fast Dual-System VLA/VLM Controller with Hard Physical Safety Shield."""

    def __init__(self):
        self.debug: Dict[str, float] = {}
        self.draw: Optional[List[Dict[str, Any]]] = None
        self.vla_hud: Dict[str, Any] = {}
        self._planner: Optional[AsyncSlowPlanner] = None
        self._shield = PhysicalSafetyShield()
        self._tracker = FastTrajectoryTracker()
        self._provider_label = "sim_vla"
        self._model_label = ""
        self._step_n = 0
        self._interventions = 0
        self._hallucinations_caught = 0
        self._last_print_t = -10.0

    def _make_provider(self):
        prov = str(VLM_PROVIDER or "auto").strip().lower()
        if prov == "auto":
            lora_dirs = (
                os.path.join(_HERE, "models", "qwen3_vl_4b_lora"),
                os.path.join(_HERE, "models", "qwen35_4b_lora"),
                os.path.join(_HERE, "models", "qwen25_vl_3b_lora"),
            )
            ckpt = os.path.join(_HERE, "models", "vla_policy.pt")
            try:
                import torch  # noqa: F401
                if any(os.path.isfile(os.path.join(d, "adapter_config.json")) for d in lora_dirs):
                    import transformers  # noqa: F401
                    import peft  # noqa: F401
                    prov = "qwen_vl"
                elif os.path.isfile(ckpt):
                    prov = "local_vla"
                else:
                    prov = "sim_vla"
            except ImportError:
                prov = "sim_vla"

        if prov == "qwen_vl":
            adapter_dir = _resolve_model_path(VLM_MODEL) if VLM_MODEL else ""
            if not os.path.isdir(adapter_dir):
                adapter_dir = ""
            p = QwenVLLoRAProvider(
                base_model=str(QWEN_BASE_MODEL),
                adapter_dir=adapter_dir,
                load_in_4bit=bool(LOAD_IN_4BIT),
                inject_hallucination=str(HALLUCINATION_MODE),
            )
            base_tag = os.path.basename(str(QWEN_BASE_MODEL).rstrip("/"))
            self._provider_label = f"{base_tag}-LoRA" if adapter_dir else base_tag
            self._model_label = os.path.basename(adapter_dir) if adapter_dir else base_tag
            return p
        if prov == "local_vla":
            ckpt = _resolve_model_path(VLM_MODEL)
            p = LocalVLAProvider(
                ckpt_path=ckpt,
                vision_only=bool(VISION_ONLY),
                inject_hallucination=str(HALLUCINATION_MODE),
            )
            self._provider_label = "Local-VLA"
            self._model_label = os.path.basename(ckpt)
            return p
        if prov == "openai":
            model = VLM_MODEL if not VLM_MODEL.endswith(".pt") else "gpt-4o-mini"
            p = OpenAICompatProvider(model=model, base_url=VLM_BASE_URL, api_key_env=VLM_API_KEY_ENV)
            self._provider_label = "OpenAI-VLM"
            self._model_label = model
            return p
        if prov == "gemini":
            model = VLM_MODEL if not VLM_MODEL.endswith(".pt") else "gemini-2.5-flash"
            key_env = "GEMINI_API_KEY" if VLM_API_KEY_ENV == "OPENAI_API_KEY" else VLM_API_KEY_ENV
            p = GeminiProvider(model=model, api_key_env=key_env)
            self._provider_label = "Gemini-VLM"
            self._model_label = model
            return p
        p = SimVLAProvider(
            model="sim-vla-cot-v1",
            target_kmh=float(TARGET_KMH),
            latency_ms=float(SIM_VLA_LATENCY_MS),
            hallucination_mode=str(HALLUCINATION_MODE),
        )
        self._provider_label = "Sim-VLA"
        self._model_label = "sim-vla-cot-v1"
        return p

    def reset(self):
        if self._planner is not None:
            self._planner.close()
            self._planner = None
        self._shield = PhysicalSafetyShield(
            mu=float(MU),
            friction_use=float(FRICTION_USE),
            stale_timeout_s=float(STALE_TIMEOUT_S),
        )
        self._tracker = FastTrajectoryTracker()
        self._step_n = 0
        self._interventions = 0
        self._hallucinations_caught = 0
        self._last_print_t = -10.0
        provider = self._make_provider()
        self._planner = AsyncSlowPlanner(provider, max_hz=float(SLOW_HZ))
        print(
            f"[VLA+Shield] 启动异步双频驾驶 | 慢系统={self._provider_label} ({self._model_label}, ≤{SLOW_HZ:g}Hz) | "
            f"物理安全盾={'开启' if SHIELD_ENABLED else '关闭(裸VLA消融)'} (μ={MU:g}, η={FRICTION_USE:g})"
            + (f" | 幻觉压测={HALLUCINATION_MODE}" if str(HALLUCINATION_MODE).lower() != "none" else "")
        )

    def _build_obs(self, exports: Dict[str, Any], t: float, scene: Optional[Dict[str, Any]]) -> VLAObservation:
        sc = scene or {}
        units = sc.get("units") or {}
        sp_u = units.get("speed", "km/h")
        ang_u = units.get("angle", "deg")
        rate_u = units.get("rate", "deg/s")

        ego = sc.get("ego") or {}
        x = float(ego.get("X", exports.get("Xo", 0.0)))
        y = float(ego.get("Y", exports.get("Yo", 0.0)))
        yaw = _to_rad(float(ego.get("Yaw", exports.get("Yaw", 0.0))), ang_u)
        vx_ms = _to_ms(float(exports.get("Vx", 0.0)), sp_u)
        avz = float(exports.get("AVz", 0.0))
        yaw_rate = avz if rate_u == "rad/s" else math.radians(avz)

        lane = sc.get("lane") or {}
        lw = float(lane.get("width") or 3.5)
        loff = float(lane.get("offset") or 0.0)
        herr = _to_rad(float(lane.get("heading_err") or 0.0), ang_u)
        c_rel = [(float(p[0]), float(p[1])) for p in (lane.get("center_rel") or [])]
        l_state = str(lane.get("light_state") or "none").lower()
        l_dist = lane.get("light_dist")
        l_dist_f = float(l_dist) if l_dist is not None else None

        # Normalize obstacle speeds to km/h internally
        objs = []
        for o in (sc.get("objects") or []):
            od = dict(o)
            if sp_u == "m/s":
                if "rel_vx" in od:
                    od["rel_vx"] = float(od["rel_vx"]) * 3.6
                if "rel_vy" in od:
                    od["rel_vy"] = float(od["rel_vy"]) * 3.6
            objs.append(od)

        # Grab front RGB sensor if available (avoid JPEG encoding overhead for local_vla)
        cam_raw = None
        cam_b64 = None
        sensors = sc.get("sensors") or {}
        if CAMERA_SENSOR in sensors:
            cam_raw = sensors[CAMERA_SENSOR].get("data")
        elif sensors:
            for sv in sensors.values():
                if str(sv.get("type", "")).lower() in ("rgb", "camera_rgb"):
                    cam_raw = sv.get("data")
                    break
        if cam_raw is not None and self._provider_label in ("OpenAI-VLM", "Gemini-VLM"):
            cam_b64 = encode_camera_jpeg_b64(cam_raw)

        def _same_lane(val: Any) -> bool:
            if isinstance(val, bool):
                return val
            return str(val or "").strip().lower() == "same"

        return VLAObservation(
            sim_t=float(t),
            wall_t=time.perf_counter(),
            pose=SE2Pose(x=x, y=y, yaw_rad=yaw),
            speed_ms=max(0.0, vx_ms),
            yaw_rate_rads=yaw_rate,
            lane_width=lw,
            lane_offset=loff,
            heading_err_rad=herr,
            has_left_lane=_same_lane(lane.get("left_lane")),
            has_right_lane=_same_lane(lane.get("right_lane")),
            light_state=l_state,
            light_dist=l_dist_f,
            center_rel=c_rel,
            objects=objs,
            front_jpeg_b64=cam_b64,
            front_rgb_raw=cam_raw,
            mission=str(MISSION_PROMPT),
        )

    def control(self, exports: Dict[str, Any], t: float, dt: float, scene: Optional[Dict[str, Any]] = None):
        if self._planner is None:
            self.reset()
        self._step_n += 1
        obs = self._build_obs(exports, t, scene)

        # Non-blocking submit to Slow-System VLM/VLA background thread
        self._planner.submit(obs, force=(self._step_n == 1))
        plan, vlm_err, slow_hz, completed = self._planner.latest()
        plan_age_s = max(0.0, float(t) - plan.sim_t_stamp) if plan is not None else 0.0

        # Fast-System latency-compensated tracking + Physical Safety Shield projection
        ax_nom, delta_nom, vla_wps_cur = self._tracker.compute_nominal(plan, obs, default_kmh=float(TARGET_KMH))
        sr = self._shield.filter(
            ax_nom=ax_nom,
            delta_nom=delta_nom,
            obs=obs,
            dt=dt,
            plan_age_s=plan_age_s,
            shield_enabled=bool(SHIELD_ENABLED),
        )

        if sr.active:
            self._interventions += 1
            if plan is not None and plan.hallucinated:
                self._hallucinations_caught += 1

        intv_pct = 100.0 * self._interventions / max(1, self._step_n)

        # 3D & 2D Trajectory visualization: Magenta = VLA raw proposal, Green/Amber = Shielded execution
        if DRAW:
            lines: List[Dict[str, Any]] = []
            if len(obs.center_rel) >= 2:
                lines.append({"points": obs.center_rel[:18], "color": [72, 132, 244], "width": 0.04})
            if len(vla_wps_cur) >= 2:
                pts_vla = [(0.0, 0.0)] + [p for p in vla_wps_cur if p[0] > 0.2]
                lines.append({"points": pts_vla, "color": [217, 70, 239], "width": 0.07})
            safe_pts = self._tracker.simulate_safe_trajectory(
                sr.ax_safe, sr.delta_safe, obs.speed_ms, obs.heading_err_rad, self._shield.L, self._shield.K_us
            )
            lines.append({
                "points": safe_pts,
                "color": [245, 158, 11] if sr.active else [34, 197, 94],
                "width": 0.13,
            })
            self.draw = lines

        # Structured real-time KPIs for bottom Plots & CarSim Custom X-Y workbench
        vla_spd = plan.target_speed_kmh if plan is not None else float(TARGET_KMH)
        self.debug = {
            "安全盾介入": 1.0 if sr.active else 0.0,
            "CBF_安全裕度(m)": round(max(-5.0, min(25.0, sr.cbf_margin)), 3),
            "摩擦圆利用率": round(sr.friction_ratio, 3),
            "转向修正量(°)": round(sr.delta_steer_deg, 2),
            "纵向修正量(m/s²)": round(sr.delta_ax, 3),
            "VLA_目标车速": round(vla_spd, 1),
            "VLA_延迟(ms)": round(plan.latency_ms if plan is not None else 0.0, 1),
            "最小TTC(s)": round(min(20.0, sr.min_ttc), 2),
        }

        # Structured HUD payload rendered natively in C++ Viewport Glass Overlay
        intent_key = plan.intent if plan is not None else "lane_keep"
        reasoning = plan.reasoning if plan is not None else "等待慢系统首帧 VLA 推理结果，快系统保持安全车道居中..."
        if vlm_err:
            reasoning = f"慢系统异常（已由安全盾接管）：{vlm_err}"
        self.vla_hud = {
            "provider": self._provider_label,
            "model": self._model_label,
            "mission": str(MISSION_PROMPT),
            "intent": intent_key,
            "intent_cn": INTENT_LABELS.get(intent_key, intent_key),
            "reasoning": reasoning,
            "confidence": round(plan.confidence if plan is not None else 0.0, 3),
            "risk": plan.risk_level if plan is not None else "low",
            "latency_ms": round(plan.latency_ms if plan is not None else 0.0, 1),
            "slow_hz": round(slow_hz, 1),
            "plan_age_ms": round(plan_age_s * 1000.0, 0),
            "vla_speed_kmh": round(vla_spd, 1),
            "safe_speed_kmh": round(sr.safe_speed_kmh, 1),
            "shield_enabled": bool(SHIELD_ENABLED),
            "shield_active": bool(sr.active),
            "shield_reason": sr.reason_text if SHIELD_ENABLED else "安全盾已关闭（裸 VLA）",
            "cbf_margin": round(max(-5.0, min(25.0, sr.cbf_margin)), 2),
            "friction_ratio": round(sr.friction_ratio, 3),
            "delta_ax": round(sr.delta_ax, 2),
            "delta_steer_deg": round(sr.delta_steer_deg, 1),
            "intervention_pct": round(intv_pct, 1),
            "hallucinated": bool(plan.hallucinated) if plan is not None else False,
            "completed": int(completed),
        }

        if t - self._last_print_t >= 4.0:
            self._last_print_t = t
            print(
                f"[VLA+Shield t={t:5.1f}s] {INTENT_LABELS.get(intent_key, intent_key)} | "
                f"v={obs.speed_ms*3.6:4.1f}/{vla_spd:4.0f}km/h | "
                f"安全盾={'介入('+sr.reason_text+')' if sr.active else '放行'} | "
                f"CBF={sr.cbf_margin:+.2f}m | μ用率={sr.friction_ratio*100:.0f}% | 累计介入={intv_pct:.1f}%"
            )

        if str(OUTPUT).strip().lower() == "ax_delta":
            return [sr.ax_safe, sr.delta_safe]
        return self._tracker.to_carsim_action(sr.ax_safe, sr.delta_safe, obs.speed_ms, dt, exports)

    def finish(self, reason: str = ""):
        if self._planner is not None:
            self._planner.close()
            self._planner = None
        intv_pct = 100.0 * self._interventions / max(1, self._step_n)
        print(
            f"[VLA+Shield] 运行结束（{reason or '完成'}）| 总步数={self._step_n} | "
            f"安全盾介入={self._interventions} 次（{intv_pct:.1f}%）| 拦截幻觉帧={self._hallucinations_caught}"
        )
