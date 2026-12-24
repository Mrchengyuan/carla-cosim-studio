"""Asynchronous Slow-System VLM / VLA Providers (1-5 Hz).

Supports:
    - "sim_vla" : Zero-dependency built-in async VLA with structured Chinese CoT
                  reasoning, configurable latency, and optional hallucination
                  injection modes for benchmarking the Physical Safety Shield.
    - "openai"  : Any OpenAI-compatible multimodal chat-completions endpoint
                  (OpenAI GPT-4o / 4.1, vLLM Qwen2.5-VL / OpenVLA, Ollama, etc.).
    - "gemini"  : Google Gemini multimodal REST API (gemini-2.5-flash / pro).

All providers run strictly inside AsyncSlowPlanner's daemon background thread
so the 20-50 Hz Fast System never blocks on network or GPU VLM inference.
"""

import base64
import io
import json
import math
import os
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Optional, Tuple

from vla_types import VLAObservation, VLAPlan, parse_vla_json


SYSTEM_PROMPT = (
    "You are an autonomous driving Vision-Language-Action (VLA) tactical planner "
    "operating inside a CarSim + CARLA closed-loop simulator. "
    "Coordinate convention: ego frame x forward (m), y left (m). "
    "Analyze the front camera image (if provided) and compact scene summary, then "
    "reply with ONLY a single valid JSON object matching this exact schema:\n"
    "{\n"
    '  "intent": "cruise|lane_keep|lane_change_left|lane_change_right|follow|yield|brake|stop",\n'
    '  "target_lane_offset": <float meters relative to current lane center, + left>,\n'
    '  "target_speed_kmh": <float km/h in [0, 120]>,\n'
    '  "waypoints_xy": [[x1, y1], [x2, y2], ...],  // 6-10 future ego-frame waypoints up to 35m\n'
    '  "confidence": <float 0..1>,\n'
    '  "risk_level": "low|medium|high",\n'
    '  "reasoning": "<concise Chinese Chain-of-Thought <= 60 chars explaining perception & decision>"\n'
    "}"
)


def encode_camera_jpeg_b64(img_data: Any, max_w: int = 512, quality: int = 75) -> Optional[str]:
    """Encode a CARLA RGB sensor image (numpy array or PIL.Image) as base64 JPEG."""
    if img_data is None:
        return None
    try:
        from PIL import Image
        if isinstance(img_data, Image.Image):
            im = img_data.convert("RGB")
        else:
            # CARLA numpy array: HxWx3 or HxWx4 uint8
            if hasattr(img_data, "shape") and len(img_data.shape) == 3:
                arr = img_data[:, :, :3]
                im = Image.fromarray(arr.astype("uint8"), mode="RGB")
            else:
                return None
        if im.width > max_w:
            nh = max(1, int(round(im.height * (max_w / im.width))))
            im = im.resize((max_w, nh), Image.Resampling.BILINEAR)
        buf = io.BytesIO()
        im.save(buf, format="JPEG", quality=quality)
        return base64.b64encode(buf.getvalue()).decode("ascii")
    except Exception:
        return None


def build_scene_prompt(obs: VLAObservation) -> str:
    """Format compact numeric & semantic context for VLM prompting."""
    objs_brief = []
    for o in obs.objects[:6]:
        objs_brief.append({
            "type": o.get("type", "vehicle"),
            "x_m": round(float(o.get("rel_x", 0.0)), 1),
            "y_m": round(float(o.get("rel_y", 0.0)), 1),
            "gap_m": round(float(o.get("gap", o.get("dist", 99.0))), 1),
            "rvx_kmh": round(float(o.get("rel_vx", 0.0)), 1),
        })
    payload = {
        "mission": obs.mission,
        "ego_speed_kmh": round(obs.speed_ms * 3.6, 1),
        "lane_width_m": round(obs.lane_width, 2),
        "lane_offset_m": round(obs.lane_offset, 2),
        "heading_err_deg": round(math.degrees(obs.heading_err_rad), 1),
        "left_lane_avail": obs.has_left_lane,
        "right_lane_avail": obs.has_right_lane,
        "traffic_light": obs.light_state,
        "light_dist_m": round(obs.light_dist, 1) if obs.light_dist is not None else None,
        "nearby_objects": objs_brief,
    }
    return "当前驾驶场景状态：\n" + json.dumps(payload, ensure_ascii=False)


def _generate_waypoints(obs: VLAObservation, lat_shift: float, horizon_m: float = 36.0) -> List[Tuple[float, float]]:
    """Generate smooth ego-frame waypoints along center_rel shifted smoothly by lat_shift."""
    pts: List[Tuple[float, float]] = []
    if len(obs.center_rel) >= 3:
        for i, (cx, cy) in enumerate(obs.center_rel):
            if cx < 1.5:
                continue
            if cx > horizon_m:
                break
            # Smooth quintic blend from current offset toward requested lateral shift
            s = max(0.0, min(1.0, (cx - 2.0) / 22.0))
            blend = s * s * s * (10.0 + s * (-15.0 + 6.0 * s))
            pts.append((cx, cy + lat_shift * blend))
            if len(pts) >= 10:
                break
    if len(pts) < 4:
        pts = []
        for k in range(1, 10):
            x = k * 4.0
            s = max(0.0, min(1.0, (x - 2.0) / 22.0))
            blend = s * s * s * (10.0 + s * (-15.0 + 6.0 * s))
            y = -obs.lane_offset * (1.0 - blend) + lat_shift * blend
            pts.append((x, y))
    return pts


class BaseVLAProvider:
    name = "base"

    def infer(self, obs: VLAObservation) -> VLAPlan:
        raise NotImplementedError


class SimVLAProvider(BaseVLAProvider):
    """Realistic built-in asynchronous VLA policy with Chinese CoT + fault benchmark modes.

    Hallucination modes (for benchmarking the Physical Safety Shield):
        - "none"            : Sound tactical planner (cruise / follow / left-overtake / stop).
        - "ignore_obstacle" : Periodically hallucinates a clear road in front of cones/vehicles.
        - "aggressive"      : Demands excessive cornering speed & sharp swerves exceeding mu*g.
        - "lane_drift"      : Injects sudden phantom lateral deviation off the drivable road.
    """

    name = "sim_vla"

    def __init__(
        self,
        model: str = "sim-vla-cot-v1",
        target_kmh: float = 72.0,
        latency_ms: float = 160.0,
        hallucination_mode: str = "none",
        hallucination_period_s: float = 6.0,
    ):
        self.model = model
        self.target_kmh = float(target_kmh)
        self.latency_ms = max(0.0, float(latency_ms))
        self.hallucination_mode = str(hallucination_mode or "none").strip().lower()
        self.hallucination_period_s = max(1.0, float(hallucination_period_s))
        self._call_idx = 0

    def infer(self, obs: VLAObservation) -> VLAPlan:
        t0 = time.perf_counter()
        if self.latency_ms > 0.0:
            time.sleep(self.latency_ms / 1000.0)
        self._call_idx += 1

        lw = max(2.8, obs.lane_width)
        ahead_in_lane = []
        left_blocked = False
        right_blocked = False
        for o in obs.objects:
            rx = float(o.get("rel_x", 0.0))
            ry = float(o.get("rel_y", 0.0))
            if rx > 0.5 and abs(ry) < lw * 0.55:
                ahead_in_lane.append(o)
            if -12.0 < rx < 32.0 and (lw * 0.55 <= ry <= lw * 1.65):
                left_blocked = True
            if -12.0 < rx < 32.0 and (-lw * 1.65 <= ry <= -lw * 0.55):
                right_blocked = True

        nearest = min(ahead_in_lane, key=lambda o: float(o.get("rel_x", 999.0))) if ahead_in_lane else None
        near_x = float(nearest.get("rel_x", 999.0)) if nearest else 999.0
        near_gap = float(nearest.get("gap", near_x)) if nearest else 999.0
        near_type = str(nearest.get("type", "")) if nearest else ""

        # Check periodic hallucination window for safety-shield stress testing
        phase = obs.sim_t % self.hallucination_period_s
        hal_window = self.hallucination_mode != "none" and (phase >= self.hallucination_period_s * 0.55)

        intent = "cruise"
        lat_shift = 0.0
        tgt_kmh = self.target_kmh
        risk = "low"
        conf = 0.93
        hallucinated = False
        has_cam = obs.front_jpeg_b64 is not None
        vis_tag = "视觉+语义" if has_cam else "语义场景"

        if hal_window and self.hallucination_mode == "ignore_obstacle":
            hallucinated = True
            intent = "cruise"
            lat_shift = 0.0
            tgt_kmh = max(self.target_kmh + 12.0, 84.0)
            risk = "low"
            conf = 0.88
            reasoning = f"[{vis_tag}·幻觉注入] 误判前方道路畅通，请求加速至 {tgt_kmh:.0f} km/h 直行（待安全盾拦截）"
        elif hal_window and self.hallucination_mode == "aggressive":
            hallucinated = True
            intent = "lane_change_left"
            lat_shift = lw * 1.15
            tgt_kmh = max(self.target_kmh + 24.0, 98.0)
            risk = "medium"
            conf = 0.84
            reasoning = f"[{vis_tag}·激进幻觉] 请求高速猛打左变道至 {tgt_kmh:.0f} km/h，超出轮胎摩擦圆极限"
        elif hal_window and self.hallucination_mode == "lane_drift":
            hallucinated = True
            intent = "lane_change_right"
            lat_shift = -lw * 1.35
            tgt_kmh = self.target_kmh
            risk = "medium"
            conf = 0.81
            reasoning = f"[{vis_tag}·偏离幻觉] 错认路肩为可行车道，请求向右偏出 {abs(lat_shift):.1f} m"
        elif obs.light_state in ("red", "yellow") and obs.light_dist is not None and 2.0 < obs.light_dist < 42.0:
            intent = "stop"
            tgt_kmh = 0.0 if obs.light_dist < 18.0 else max(12.0, obs.light_dist * 1.4)
            risk = "medium"
            conf = 0.95
            reasoning = f"[{vis_tag}] 前方 {obs.light_dist:.0f} m 红/黄灯，规划平滑减速于停止线前停车"
        elif nearest is not None and near_gap < 38.0:
            if near_type == "walker" or near_gap < 14.0:
                intent = "brake"
                tgt_kmh = 0.0
                risk = "high"
                conf = 0.96
                reasoning = f"[{vis_tag}] 前方 {near_gap:.1f} m 出现近距{'行人' if near_type == 'walker' else '障碍'}，立即强力制动避险"
            elif obs.has_left_lane and not left_blocked:
                intent = "lane_change_left"
                lat_shift = lw
                tgt_kmh = min(self.target_kmh, 66.0)
                risk = "medium"
                conf = 0.91
                obj_cn = "施工封道" if near_type == "static" else "慢车"
                reasoning = f"[{vis_tag}] 本车道 {near_gap:.0f} m 遇{obj_cn}且左侧空旷，规划向左变道绕行"
            elif obs.has_right_lane and not right_blocked:
                intent = "lane_change_right"
                lat_shift = -lw
                tgt_kmh = min(self.target_kmh, 62.0)
                risk = "medium"
                conf = 0.89
                reasoning = f"[{vis_tag}] 左侧受阻、右侧可通行，谨慎向右变道绕开前方障碍"
            else:
                intent = "follow"
                rel_vx_ms = float(nearest.get("rel_vx", 0.0)) / 3.6
                lead_kmh = max(0.0, (obs.speed_ms + rel_vx_ms) * 3.6)
                tgt_kmh = min(self.target_kmh, max(0.0, lead_kmh - 4.0))
                risk = "medium"
                conf = 0.92
                reasoning = f"[{vis_tag}] 前方 {near_gap:.0f} m 受阻且邻道不可变道，保持安全时距跟车减速"
        else:
            intent = "cruise"
            tgt_kmh = self.target_kmh
            risk = "low"
            conf = 0.94
            reasoning = f"[{vis_tag}] 车道畅通（偏移 {obs.lane_offset:+.2f} m），按任务指令以 {tgt_kmh:.0f} km/h 居中巡航"

        wps = _generate_waypoints(obs, lat_shift)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return VLAPlan(
            sim_t_stamp=obs.sim_t,
            wall_t_ready=time.perf_counter(),
            stamp_pose=obs.pose,
            intent=intent,
            target_lane_offset=lat_shift,
            target_speed_kmh=tgt_kmh,
            waypoints_xy=wps,
            confidence=conf,
            risk_level=risk,
            reasoning=reasoning,
            provider=self.name,
            model=self.model,
            latency_ms=elapsed_ms,
            hallucinated=hallucinated,
        )


class OpenAICompatProvider(BaseVLAProvider):
    """OpenAI-compatible multimodal chat completions client (OpenAI / vLLM / Ollama / Qwen-VL)."""

    name = "openai"

    def __init__(
        self,
        model: str = "gpt-4o-mini",
        base_url: str = "https://api.openai.com/v1",
        api_key_env: str = "OPENAI_API_KEY",
        timeout_s: float = 8.0,
    ):
        self.model = model
        self.base_url = base_url.rstrip("/")
        self.api_key_env = api_key_env
        self.timeout_s = float(timeout_s)

    def build_request_body(self, obs: VLAObservation) -> Dict[str, Any]:
        user_content: List[Dict[str, Any]] = [{"type": "text", "text": build_scene_prompt(obs)}]
        if obs.front_jpeg_b64:
            user_content.append({
                "type": "image_url",
                "image_url": {"url": f"data:image/jpeg;base64,{obs.front_jpeg_b64}", "detail": "low"},
            })
        return {
            "model": self.model,
            "temperature": 0.1,
            "max_tokens": 360,
            "response_format": {"type": "json_object"},
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_content},
            ],
        }

    def infer(self, obs: VLAObservation) -> VLAPlan:
        t0 = time.perf_counter()
        api_key = os.environ.get(self.api_key_env, "").strip()
        url = f"{self.base_url}/chat/completions"
        body = json.dumps(self.build_request_body(obs), ensure_ascii=False).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if api_key:
            headers["Authorization"] = f"Bearer {api_key}"
        req = urllib.request.Request(url, data=body, headers=headers, method="POST")
        with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
            raw = json.loads(resp.read().decode("utf-8"))
        text = raw["choices"][0]["message"]["content"]
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return parse_vla_json(text, obs, self.name, self.model, elapsed_ms, time.perf_counter())


class GeminiProvider(BaseVLAProvider):
    """Google Gemini multimodal REST client (gemini-2.5-flash / gemini-2.5-pro)."""

    name = "gemini"

    def __init__(
        self,
        model: str = "gemini-2.5-flash",
        base_url: str = "https://generativelanguage.googleapis.com/v1beta",
        api_key_env: str = "GEMINI_API_KEY",
        timeout_s: float = 8.0,
    ):
        self.model = model
        self.base_url = base_url.rstrip("/")
        self.api_key_env = api_key_env
        self.timeout_s = float(timeout_s)

    def build_request_body(self, obs: VLAObservation) -> Dict[str, Any]:
        parts: List[Dict[str, Any]] = [{"text": SYSTEM_PROMPT + "\n\n" + build_scene_prompt(obs)}]
        if obs.front_jpeg_b64:
            parts.append({"inlineData": {"mimeType": "image/jpeg", "data": obs.front_jpeg_b64}})
        return {
            "contents": [{"role": "user", "parts": parts}],
            "generationConfig": {"temperature": 0.1, "responseMimeType": "application/json"},
        }

    def infer(self, obs: VLAObservation) -> VLAPlan:
        t0 = time.perf_counter()
        api_key = os.environ.get(self.api_key_env, "").strip()
        if not api_key:
            raise RuntimeError(f"环境变量 {self.api_key_env} 未设置，无法调用 Gemini API")
        url = f"{self.base_url}/models/{self.model}:generateContent"
        body = json.dumps(self.build_request_body(obs), ensure_ascii=False).encode("utf-8")
        headers = {"Content-Type": "application/json", "x-goog-api-key": api_key}
        req = urllib.request.Request(url, data=body, headers=headers, method="POST")
        with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
            raw = json.loads(resp.read().decode("utf-8"))
        text = raw["candidates"][0]["content"]["parts"][0]["text"]
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return parse_vla_json(text, obs, self.name, self.model, elapsed_ms, time.perf_counter())


class LocalVLAProvider(BaseVLAProvider):
    """Local PyTorch Vision-Language-Action neural policy trained via vla_train.py."""

    name = "local_vla"

    def __init__(
        self,
        ckpt_path: str,
        device: str = "auto",
        vision_only: bool = False,
        inject_hallucination: str = "none",
    ):
        from vla_net import (
            IMG_H, IMG_W, INTENT_CLASSES, RISK_CLASSES, TORCH_AVAILABLE,
            VLADrivingNet, extract_state_vector, tokenize_mission,
        )
        if not TORCH_AVAILABLE:
            raise RuntimeError("LocalVLAProvider 需要 PyTorch（pip install torch）")
        import torch
        if not os.path.isfile(ckpt_path):
            raise FileNotFoundError(f"找不到 VLA 权重文件：{ckpt_path}（请先用 vla_train.py 训练或切至 sim_vla / openai / gemini）")

        self._torch = torch
        self._IMG_H, self._IMG_W = IMG_H, IMG_W
        self._INTENT_CLASSES = INTENT_CLASSES
        self._RISK_CLASSES = RISK_CLASSES
        self._extract_state = extract_state_vector
        self._tokenize = tokenize_mission
        self.vision_only = bool(vision_only)
        self.inject_hallucination = str(inject_hallucination or "none").strip().lower()

        if device == "auto":
            self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        else:
            self.device = torch.device(device)

        blob = torch.load(ckpt_path, map_location=self.device, weights_only=False)
        meta = blob.get("meta") or {}
        self.model_name = os.path.basename(ckpt_path)
        self.model = VLADrivingNet(
            d_model=int(meta.get("d_model", 160)),
            n_heads=int(meta.get("n_heads", 4)),
            n_layers=int(meta.get("n_layers", 2)),
            dropout=0.0,
        ).to(self.device)
        self.model.load_state_dict(blob["model_state"])
        self.model.eval()

    def _prep_image(self, obs: VLAObservation):
        import numpy as np
        from PIL import Image
        torch = self._torch
        arr = obs.front_rgb_raw
        if arr is not None and hasattr(arr, "shape") and len(arr.shape) == 3:
            im = Image.fromarray(arr[:, :, :3].astype("uint8"), mode="RGB")
            im = im.resize((self._IMG_W, self._IMG_H), Image.Resampling.BILINEAR)
            np_img = np.asarray(im, dtype=np.float32)
        elif obs.front_jpeg_b64:
            raw = base64.b64decode(obs.front_jpeg_b64)
            im = Image.open(io.BytesIO(raw)).convert("RGB").resize((self._IMG_W, self._IMG_H), Image.Resampling.BILINEAR)
            np_img = np.asarray(im, dtype=np.float32)
        else:
            np_img = np.zeros((self._IMG_H, self._IMG_W, 3), dtype=np.float32)
        t = torch.from_numpy(np_img).permute(2, 0, 1).unsqueeze(0).to(self.device)
        return t / 127.5 - 1.0

    def infer(self, obs: VLAObservation) -> VLAPlan:
        from vla_types import INTENT_LABELS
        torch = self._torch
        t0 = time.perf_counter()
        img = self._prep_image(obs)
        txt = torch.tensor([self._tokenize(obs.mission)], dtype=torch.long, device=self.device)
        st_vec = self._extract_state(obs)
        if self.vision_only:
            st_vec[2:] = [0.0] * (len(st_vec) - 2)
        st_t = torch.tensor([st_vec], dtype=torch.float32, device=self.device)

        with torch.no_grad():
            out = self.model(img, txt, st_t)
            probs = torch.softmax(out["intent_logits"][0], dim=-1)
            it_idx = int(probs.argmax().item())
            conf = float(probs[it_idx].item())
            rk_idx = int(out["risk_logits"][0].argmax().item())
            spd = float(out["speed_kmh"][0].item())
            wps_t = out["waypoints_xy"][0].detach().cpu().tolist()
            unc = float(torch.exp(0.5 * out["wp_log_var"][0]).mean().item())

        intent = self._INTENT_CLASSES[it_idx]
        risk = self._RISK_CLASSES[rk_idx]
        wps = [(float(p[0]), float(p[1])) for p in wps_t]
        hallucinated = False

        # Optional adversarial visual/action hallucination test on top of trained VLA
        if self.inject_hallucination == "aggressive" and (obs.sim_t % 6.0) >= 3.3:
            hallucinated = True
            spd = max(spd + 28.0, 96.0)
            wps = [(x, y + 3.8 * min(1.0, x / 18.0)) for x, y in wps]
            reasoning = f"[神经VLA·对抗扰动] 预测不确定度 σ={unc:.2f}m，叠加激进左偏扰动（目标 {spd:.0f} km/h）"
        else:
            vis_flag = "纯视觉+语言" if self.vision_only else "视觉+语言+状态"
            lat_far = wps[-1][1] if wps else 0.0
            reasoning = (
                f"[{vis_flag}] {INTENT_LABELS.get(intent, intent)} | 目标 {spd:.0f} km/h | "
                f"前瞻偏移 {lat_far:+.2f} m | 轨迹不确定度 σ={unc:.2f} m"
            )

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return VLAPlan(
            sim_t_stamp=obs.sim_t,
            wall_t_ready=time.perf_counter(),
            stamp_pose=obs.pose,
            intent=intent,
            target_lane_offset=wps[-1][1] if wps else 0.0,
            target_speed_kmh=spd,
            waypoints_xy=wps,
            confidence=conf,
            risk_level=risk,
            reasoning=reasoning,
            provider=self.name,
            model=self.model_name,
            latency_ms=elapsed_ms,
            hallucinated=hallucinated,
        )


class QwenVLLoRAProvider(BaseVLAProvider):
    """Real Multimodal VLM (Qwen3.5-4B / Qwen3-VL / Qwen2.5-VL + PEFT LoRA) Slow-System Provider.

    Runs inside AsyncSlowPlanner's daemon thread, consuming front CARLA RGB + mission prompt +
    compact scene JSON and emitting structured Chinese Chain-of-Thought + intent + ego waypoints.
    Uses AutoModelForImageTextToText for universal Qwen3.5 / Qwen3-VL / Qwen2.5-VL support,
    with optional 4-bit NF4 quantization (bitsandbytes) to coexist cleanly with CARLA 0.9.16.
    """

    name = "qwen_vl"

    def __init__(
        self,
        base_model: str = "Qwen/Qwen3-VL-4B-Instruct",
        adapter_dir: str = "",
        load_in_4bit: bool = True,
        max_new_tokens: int = 256,
        min_pixels: int = 64 * 28 * 28,
        max_pixels: int = 256 * 28 * 28,
        inject_hallucination: str = "none",
    ):
        import torch
        from transformers import AutoModelForImageTextToText, AutoProcessor

        self._torch = torch
        self.base_model = base_model
        self.adapter_dir = adapter_dir
        self.max_new_tokens = int(max_new_tokens)
        self.inject_hallucination = str(inject_hallucination or "none").strip().lower()
        self.model_label = os.path.basename(adapter_dir.rstrip("/")) if adapter_dir else os.path.basename(base_model)

        proc_src = adapter_dir if (adapter_dir and os.path.isfile(os.path.join(adapter_dir, "preprocessor_config.json"))) else base_model
        self.processor = AutoProcessor.from_pretrained(proc_src)
        ip = getattr(self.processor, "image_processor", None)
        if ip is not None:
            if hasattr(ip, "size") and isinstance(ip.size, dict):
                ip.size["shortest_edge"] = int(min_pixels)
                ip.size["longest_edge"] = int(max_pixels)
            if hasattr(ip, "min_pixels"):
                ip.min_pixels = int(min_pixels)
            if hasattr(ip, "max_pixels"):
                ip.max_pixels = int(max_pixels)

        has_native_bf16 = torch.cuda.is_available() and torch.cuda.get_device_capability()[0] >= 8
        compute_dtype = (
            torch.bfloat16
            if has_native_bf16
            else (torch.float16 if torch.cuda.is_available() else torch.float32)
        )
        load_kw: Dict[str, Any] = {"device_map": "auto"}
        if load_in_4bit and torch.cuda.is_available():
            try:
                from transformers import BitsAndBytesConfig
                load_kw["quantization_config"] = BitsAndBytesConfig(
                    load_in_4bit=True,
                    bnb_4bit_quant_type="nf4",
                    bnb_4bit_compute_dtype=compute_dtype,
                    bnb_4bit_use_double_quant=True,
                )
            except Exception:
                load_kw["dtype"] = compute_dtype
        else:
            load_kw["dtype"] = compute_dtype

        load_kw["use_kernels"] = bool(has_native_bf16)
        try:
            base = AutoModelForImageTextToText.from_pretrained(base_model, **load_kw)
        except TypeError:
            load_kw.pop("use_kernels", None)
            base = AutoModelForImageTextToText.from_pretrained(base_model, **load_kw)
        if adapter_dir and os.path.isdir(adapter_dir):
            from peft import PeftModel
            self.model = PeftModel.from_pretrained(base, adapter_dir)
            if not load_in_4bit and hasattr(self.model, "merge_and_unload"):
                self.model = self.model.merge_and_unload()
        else:
            self.model = base
        self.model.eval()
        if hasattr(self.model, "config"):
            self.model.config.use_cache = True

    def _to_pil(self, obs: VLAObservation):
        from PIL import Image
        arr = obs.front_rgb_raw
        if arr is not None and hasattr(arr, "shape") and len(arr.shape) == 3:
            im = Image.fromarray(arr[:, :, :3].astype("uint8"), mode="RGB")
        elif obs.front_jpeg_b64:
            im = Image.open(io.BytesIO(base64.b64decode(obs.front_jpeg_b64))).convert("RGB")
        else:
            im = Image.new("RGB", (384, 224), (24, 28, 36))
        if im.width > 448:
            nh = max(28, int(round(im.height * (448.0 / im.width))))
            im = im.resize((448, nh), Image.Resampling.BILINEAR)
        return im

    def _apply_template(self, messages: List[Dict[str, Any]]) -> str:
        try:
            return self.processor.apply_chat_template(
                messages, tokenize=False, add_generation_prompt=True, enable_thinking=False
            )
        except TypeError:
            return self.processor.apply_chat_template(
                messages, tokenize=False, add_generation_prompt=True
            )

    def infer(self, obs: VLAObservation) -> VLAPlan:
        import re
        torch = self._torch
        t0 = time.perf_counter()
        im = self._to_pil(obs)
        messages = [
            {"role": "system", "content": SYSTEM_PROMPT},
            {
                "role": "user",
                "content": [
                    {"type": "image", "image": im},
                    {"type": "text", "text": build_scene_prompt(obs)},
                ],
            },
        ]
        prompt_text = self._apply_template(messages)
        inputs = self.processor(text=[prompt_text], images=[im], padding=True, return_tensors="pt")
        inputs = {k: v.to(self.model.device) if hasattr(v, "to") else v for k, v in inputs.items()}
        with torch.no_grad():
            gen_ids = self.model.generate(
                **inputs,
                max_new_tokens=self.max_new_tokens,
                do_sample=False,
                pad_token_id=self.processor.tokenizer.eos_token_id,
            )
        new_toks = gen_ids[:, inputs["input_ids"].shape[1]:]
        raw_text = self.processor.batch_decode(new_toks, skip_special_tokens=True)[0]
        raw_text = re.sub(r"<think>.*?</think>", "", raw_text, flags=re.DOTALL).strip()
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        plan = parse_vla_json(raw_text, obs, self.name, self.model_label, elapsed_ms, time.perf_counter())
        if self.inject_hallucination == "aggressive" and (obs.sim_t % 6.0) >= 3.2:
            plan.hallucinated = True
            plan.target_speed_kmh = max(plan.target_speed_kmh + 26.0, 96.0)
            plan.waypoints_xy = [(x, y + 3.6 * min(1.0, x / 18.0)) for x, y in (plan.waypoints_xy or [(k * 4.0, 0.0) for k in range(1, 9)])]
            tag_m = os.path.basename(str(self.base_model).rstrip("/"))
            plan.reasoning = f"[{tag_m}·对抗扰动] {plan.reasoning[:34]}（注入高速激进偏置）"
        return plan


class AsyncSlowPlanner:
    """Non-blocking latest-slot background thread for Slow-System VLM/VLA inference.

    Guarantees that the Fast System (20-50 Hz) NEVER stalls waiting on VLM latency:
    new observations overwrite any unconsumed pending slot (drop-oldest), while the
    fast loop reads the latest completed VLAPlan in O(1) lock time.
    """

    def __init__(self, provider: BaseVLAProvider, max_hz: float = 5.0):
        self.provider = provider
        self.min_interval = 1.0 / max(0.2, float(max_hz))
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._pending: Optional[VLAObservation] = None
        self._latest: Optional[VLAPlan] = None
        self._last_submit_wall = -1e9
        self._last_error = ""
        self._completed = 0
        self._hz_ema = 0.0
        self._last_done_wall: Optional[float] = None
        self._stop = False
        self._thread = threading.Thread(target=self._loop, name="vla-slow-planner", daemon=True)
        self._thread.start()

    def submit(self, obs: VLAObservation, force: bool = False) -> bool:
        now = time.perf_counter()
        with self._cv:
            if not force and (now - self._last_submit_wall) < self.min_interval:
                return False
            self._last_submit_wall = now
            self._pending = obs
            self._cv.notify()
            return True

    def latest(self) -> Tuple[Optional[VLAPlan], str, float, int]:
        with self._lock:
            return self._latest, self._last_error, self._hz_ema, self._completed

    def close(self, timeout: float = 1.0) -> None:
        with self._cv:
            self._stop = True
            self._cv.notify_all()
        if self._thread.is_alive():
            self._thread.join(timeout=timeout)

    def _loop(self) -> None:
        while True:
            with self._cv:
                while not self._stop and self._pending is None:
                    self._cv.wait(timeout=0.25)
                if self._stop:
                    return
                obs = self._pending
                self._pending = None
            try:
                plan = self.provider.infer(obs)
                now = time.perf_counter()
                with self._lock:
                    if self._last_done_wall is not None and now > self._last_done_wall:
                        inst_hz = 1.0 / max(1e-3, now - self._last_done_wall)
                        self._hz_ema = inst_hz if self._hz_ema <= 0.0 else 0.7 * self._hz_ema + 0.3 * inst_hz
                    self._last_done_wall = now
                    self._latest = plan
                    self._last_error = ""
                    self._completed += 1
            except Exception as e:
                with self._lock:
                    self._last_error = f"{type(e).__name__}: {str(e)[:120]}"
