"""Typed data structures, SE(2) latency compensation, and strict VLM JSON parsing."""

from dataclasses import dataclass, field
import json
import math
import re
from typing import Any, Dict, List, Optional, Sequence, Tuple


INTENT_LABELS = {
    "cruise": "巡航保持",
    "lane_keep": "车道保持",
    "lane_change_left": "向左换道绕行",
    "lane_change_right": "向右换道回归",
    "follow": "跟车减速",
    "yield": "礼让避险",
    "brake": "主动制动",
    "stop": "红灯/障碍停车",
}


@dataclass(frozen=True)
class SE2Pose:
    """Ego pose in CarSim global coordinates (x forward, y left, yaw rad CCW)."""

    x: float = 0.0
    y: float = 0.0
    yaw_rad: float = 0.0


@dataclass
class VLAObservation:
    """Snapshot captured at fast tick and handed to the async slow VLM thread."""

    sim_t: float
    wall_t: float
    pose: SE2Pose
    speed_ms: float
    yaw_rate_rads: float
    lane_width: float
    lane_offset: float
    heading_err_rad: float
    has_left_lane: bool
    has_right_lane: bool
    light_state: str
    light_dist: Optional[float]
    center_rel: List[Tuple[float, float]] = field(default_factory=list)
    objects: List[Dict[str, Any]] = field(default_factory=list)
    front_jpeg_b64: Optional[str] = None
    front_rgb_raw: Any = None
    mission: str = "安全高效沿车道行驶，遇施工或慢车择机绕行"


@dataclass
class VLAPlan:
    """Structured output of the slow VLM/VLA planner."""

    sim_t_stamp: float
    wall_t_ready: float
    stamp_pose: SE2Pose
    intent: str = "lane_keep"
    target_lane_offset: float = 0.0   # m relative to current lane center (+ left)
    target_speed_kmh: float = 60.0
    waypoints_xy: List[Tuple[float, float]] = field(default_factory=list)  # ego frame at stamp_pose
    confidence: float = 0.90
    risk_level: str = "low"           # low | medium | high
    reasoning: str = ""
    provider: str = "sim_vla"
    model: str = "sim-vla-cot-v1"
    latency_ms: float = 0.0
    hallucinated: bool = False
    raw_error: str = ""


@dataclass
class ShieldResult:
    """Output of the fast-system physical safety shield."""

    ax_nom: float
    delta_nom: float
    ax_safe: float
    delta_safe: float
    active: bool
    reasons: List[str] = field(default_factory=list)
    cbf_margin: float = 10.0          # min barrier value h (>= 0 safe)
    friction_ratio: float = 0.0       # ||[ax, ay]|| / (mu * g)
    min_ttc: float = 99.0             # s
    lon_cap_ax: float = 10.0
    lat_bounds_delta: Tuple[float, float] = (-0.5, 0.5)
    safe_speed_kmh: float = 0.0

    @property
    def reason_text(self) -> str:
        return " + ".join(self.reasons) if self.reasons else "放行"

    @property
    def delta_ax(self) -> float:
        return self.ax_safe - self.ax_nom

    @property
    def delta_steer_deg(self) -> float:
        return math.degrees(self.delta_safe - self.delta_nom)


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def transform_waypoints_se2(
    waypoints_stamp: Sequence[Tuple[float, float]],
    stamp_pose: SE2Pose,
    cur_pose: SE2Pose,
) -> List[Tuple[float, float]]:
    """Transform ego-frame waypoints captured at stamp_pose into cur_pose ego frame.

    Compensates slow-system VLM inference latency (100-500 ms) so high-speed
    closed-loop tracking remains phase-accurate while the vehicle moves.
    """
    if not waypoints_stamp:
        return []
    cs, ss = math.cos(stamp_pose.yaw_rad), math.sin(stamp_pose.yaw_rad)
    cc, sc = math.cos(cur_pose.yaw_rad), math.sin(cur_pose.yaw_rad)
    out: List[Tuple[float, float]] = []
    for px, py in waypoints_stamp:
        # Stamp ego frame -> global frame
        gx = stamp_pose.x + cs * px - ss * py
        gy = stamp_pose.y + ss * px + cs * py
        # Global frame -> current ego frame
        dx = gx - cur_pose.x
        dy = gy - cur_pose.y
        lx = cc * dx + sc * dy
        ly = -sc * dx + cc * dy
        out.append((lx, ly))
    return out


def extract_json_object(text: str) -> Dict[str, Any]:
    """Robustly extract a JSON object from raw LLM text (supports markdown fences)."""
    if not text:
        raise ValueError("empty VLM response")
    cleaned = text.strip()
    fence = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", cleaned, flags=re.S)
    if fence:
        cleaned = fence.group(1)
    else:
        first = cleaned.find("{")
        last = cleaned.rfind("}")
        if first >= 0 and last > first:
            cleaned = cleaned[first:last + 1]
    obj = json.loads(cleaned)
    if not isinstance(obj, dict):
        raise ValueError("VLM JSON root is not an object")
    return obj


def parse_vla_json(
    text: str,
    obs: VLAObservation,
    provider: str,
    model: str,
    latency_ms: float,
    wall_t_ready: float,
) -> VLAPlan:
    """Parse and sanitize a structured VLM/VLA JSON plan into VLAPlan."""
    d = extract_json_object(text)
    intent = str(d.get("intent", "lane_keep")).strip().lower()
    if intent not in INTENT_LABELS:
        intent = "lane_keep"

    def _flt(key: str, default: float, lo: float, hi: float) -> float:
        try:
            v = float(d.get(key, default))
            if not math.isfinite(v):
                return default
            return max(lo, min(hi, v))
        except (TypeError, ValueError):
            return default

    target_lane_offset = _flt("target_lane_offset", 0.0, -8.0, 8.0)
    target_speed_kmh = _flt("target_speed_kmh", max(10.0, obs.speed_ms * 3.6), 0.0, 140.0)
    confidence = _flt("confidence", 0.85, 0.0, 1.0)
    risk = str(d.get("risk_level", "low")).strip().lower()
    if risk not in ("low", "medium", "high"):
        risk = "low"
    reasoning = str(d.get("reasoning", "")).strip()[:240]

    wps: List[Tuple[float, float]] = []
    raw_wps = d.get("waypoints_xy")
    if isinstance(raw_wps, list):
        for p in raw_wps[:24]:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                try:
                    x, y = float(p[0]), float(p[1])
                    if math.isfinite(x) and math.isfinite(y) and -5.0 <= x <= 120.0 and -25.0 <= y <= 25.0:
                        wps.append((x, y))
                except (TypeError, ValueError):
                    continue

    return VLAPlan(
        sim_t_stamp=obs.sim_t,
        wall_t_ready=wall_t_ready,
        stamp_pose=obs.pose,
        intent=intent,
        target_lane_offset=target_lane_offset,
        target_speed_kmh=target_speed_kmh,
        waypoints_xy=wps,
        confidence=confidence,
        risk_level=risk,
        reasoning=reasoning or INTENT_LABELS.get(intent, intent),
        provider=provider,
        model=model,
        latency_ms=latency_ms,
    )
