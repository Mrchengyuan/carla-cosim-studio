"""Compact End-to-End Vision-Language-Action (VLA) Neural Network (PyTorch).

Inputs:
    - Front RGB camera frame (3, 96, 160)
    - Natural-language mission prompt (Chinese / English tokenized)
    - Compact ego kinematic & optional scene tokens (trained with modality dropout
      so the RGB vision encoder learns genuine visual lane/obstacle cues)

Outputs:
    - Tactical driving intent logits (6 classes) & confidence
    - 8 future ego-frame (x, y) waypoints + aleatoric log-variance uncertainty
    - Target speed (km/h) & risk level (low / medium / high)

Designed for fast training on Colab L4 GPU (~2-5 min) and real-time inference
inside the Slow-System async thread (~2 ms on L4 GPU, ~12 ms on CPU).
"""

import hashlib
import math
import re
from typing import Dict, List, Optional, Sequence, Tuple

INTENT_CLASSES = [
    "cruise",
    "lane_change_left",
    "lane_change_right",
    "follow",
    "brake",
    "stop",
]
INTENT_TO_IDX = {k: i for i, k in enumerate(INTENT_CLASSES)}
RISK_CLASSES = ["low", "medium", "high"]
RISK_TO_IDX = {k: i for i, k in enumerate(RISK_CLASSES)}

IMG_H, IMG_W = 96, 160
N_WAYPOINTS = 8
WAYPOINT_X_ANCHORS = [4.0, 8.0, 12.0, 16.0, 20.0, 24.0, 28.0, 32.0]
STATE_DIM = 12
VOCAB_SIZE = 512
MAX_TEXT_LEN = 20

# Deterministic core bilingual driving keywords pinned to fixed token IDs
_CORE_TOKENS = [
    "<pad>", "<bos>",
    "巡航", "保持", "居中", "车道", "直行", "高速", "高效", "安全", "谨慎", "低速",
    "向左", "向右", "左", "右", "变道", "换道", "绕行", "避障", "超车", "施工", "封道",
    "跟车", "减速", "刹车", "制动", "停车", "红灯", "黄灯", "礼让", "行人", "慢车",
    "cruise", "keep", "lane", "left", "right", "change", "overtake", "avoid", "cone",
    "follow", "slow", "brake", "stop", "yield", "fast", "safe", "careful", "red", "light",
]
_CORE_MAP = {tok: idx for idx, tok in enumerate(_CORE_TOKENS)}


def tokenize_mission(text: str, max_len: int = MAX_TEXT_LEN) -> List[int]:
    """Deterministic bilingual tokenizer for Chinese/English driving instructions."""
    s = (text or "").strip().lower()
    tokens: List[int] = [1]  # <bos>
    # Extract English words or Chinese 2-char/1-char spans matched against core vocab
    i = 0
    n = len(s)
    while i < n and len(tokens) < max_len:
        ch = s[i]
        if ch.isspace() or ch in ",，。.;；!！?？:：()（）[]":
            i += 1
            continue
        if "a" <= ch <= "z" or "0" <= ch <= "9":
            j = i + 1
            while j < n and ("a" <= s[j] <= "z" or "0" <= s[j] <= "9" or s[j] in "_-"):
                j += 1
            w = s[i:j]
            i = j
        else:
            # Prefer 2-char Chinese driving phrase if in core map
            if i + 2 <= n and s[i:i + 2] in _CORE_MAP:
                w = s[i:i + 2]
                i += 2
            else:
                w = ch
                i += 1
        if w in _CORE_MAP:
            tokens.append(_CORE_MAP[w])
        else:
            h = int(hashlib.md5(w.encode("utf-8")).hexdigest()[:8], 16)
            tokens.append(len(_CORE_TOKENS) + (h % (VOCAB_SIZE - len(_CORE_TOKENS))))
    while len(tokens) < max_len:
        tokens.append(0)
    return tokens[:max_len]


def extract_state_vector(obs) -> List[float]:
    """Build normalized 12D ego + compact scene state vector from VLAObservation."""
    lw = max(2.8, float(obs.lane_width))
    near_gap = 50.0
    near_rvx = 0.0
    left_blk = 0.0
    right_blk = 0.0
    for o in obs.objects:
        rx = float(o.get("rel_x", 0.0))
        ry = float(o.get("rel_y", 0.0))
        if rx > 0.5 and abs(ry) < lw * 0.55:
            g = max(0.0, float(o.get("gap", rx)))
            if g < near_gap:
                near_gap = g
                near_rvx = float(o.get("rel_vx", 0.0)) / 3.6
        if -10.0 < rx < 32.0 and (lw * 0.55 <= ry <= lw * 1.65):
            left_blk = 1.0
        if -10.0 < rx < 32.0 and (-lw * 1.65 <= ry <= -lw * 0.55):
            right_blk = 1.0
    light_red = 1.0 if obs.light_state in ("red", "yellow") else 0.0
    light_d = float(obs.light_dist) if obs.light_dist is not None else 60.0
    return [
        max(-0.5, min(1.5, float(obs.speed_ms) / 30.0)),
        max(-1.5, min(1.5, float(obs.yaw_rate_rads))),
        max(-2.0, min(2.0, float(obs.lane_offset) / 4.0)),
        max(-1.0, min(1.0, float(obs.heading_err_rad) / 0.5)),
        1.0 if obs.has_left_lane else 0.0,
        1.0 if obs.has_right_lane else 0.0,
        light_red,
        max(0.0, min(1.0, light_d / 60.0)),
        max(0.0, min(1.0, near_gap / 50.0)),
        max(-1.5, min(1.5, near_rvx / 20.0)),
        left_blk,
        right_blk,
    ]


try:
    import torch
    import torch.nn as nn
    import torch.nn.functional as F
    TORCH_AVAILABLE = True
except ImportError:
    torch = None
    nn = None
    F = None
    TORCH_AVAILABLE = False


if TORCH_AVAILABLE:

    class _ConvBlock(nn.Module):
        def __init__(self, c_in: int, c_out: int, stride: int = 2):
            super().__init__()
            self.conv1 = nn.Conv2d(c_in, c_out, kernel_size=3, stride=stride, padding=1, bias=False)
            self.gn1 = nn.GroupNorm(min(8, c_out), c_out)
            self.conv2 = nn.Conv2d(c_out, c_out, kernel_size=3, stride=1, padding=1, bias=False)
            self.gn2 = nn.GroupNorm(min(8, c_out), c_out)
            self.skip = (
                nn.Sequential(nn.Conv2d(c_in, c_out, kernel_size=1, stride=stride, bias=False),
                              nn.GroupNorm(min(8, c_out), c_out))
                if (stride != 1 or c_in != c_out) else nn.Identity()
            )

        def forward(self, x):
            h = F.silu(self.gn1(self.conv1(x)))
            h = self.gn2(self.conv2(h))
            return F.silu(h + self.skip(x))


    class _CrossAttnBlock(nn.Module):
        def __init__(self, d_model: int, n_heads: int = 4, dropout: float = 0.05):
            super().__init__()
            self.q_norm = nn.LayerNorm(d_model)
            self.kv_norm = nn.LayerNorm(d_model)
            self.attn = nn.MultiheadAttention(d_model, n_heads, dropout=dropout, batch_first=True)
            self.ff_norm = nn.LayerNorm(d_model)
            self.ff = nn.Sequential(
                nn.Linear(d_model, d_model * 2),
                nn.GELU(),
                nn.Dropout(dropout),
                nn.Linear(d_model * 2, d_model),
            )

        def forward(self, q, kv):
            qn = self.q_norm(q)
            kvn = self.kv_norm(kv)
            out, _ = self.attn(qn, kvn, kvn, need_weights=False)
            q = q + out
            q = q + self.ff(self.ff_norm(q))
            return q


    class VLADrivingNet(nn.Module):
        """Multimodal Vision-Language-Action Transformer (~1.2M parameters).

        Tokenizes front RGB image into 60 visual patch tokens (6x10), encodes
        driving mission text into command tokens + 12D ego-state token, and
        cross-attends learnable action/intent/waypoint queries over all tokens.
        """

        def __init__(self, d_model: int = 160, n_heads: int = 4, n_layers: int = 2, dropout: float = 0.08):
            super().__init__()
            self.d_model = d_model
            # Vision stem: (B, 3, 96, 160) -> (B, d_model, 6, 10) = 60 patch tokens
            self.vision = nn.Sequential(
                _ConvBlock(3, 32, stride=2),          # 48 x 80
                _ConvBlock(32, 64, stride=2),         # 24 x 40
                _ConvBlock(64, 128, stride=2),        # 12 x 20
                _ConvBlock(128, d_model, stride=2),   # 6 x 10
            )
            self.vis_pos = nn.Parameter(torch.randn(1, 60, d_model) * 0.02)

            # Language command encoder
            self.tok_emb = nn.Embedding(VOCAB_SIZE, d_model, padding_idx=0)
            self.txt_pos = nn.Parameter(torch.randn(1, MAX_TEXT_LEN, d_model) * 0.02)
            self.txt_proj = nn.Sequential(nn.LayerNorm(d_model), nn.Linear(d_model, d_model), nn.GELU())

            # Ego + scene state encoder
            self.state_enc = nn.Sequential(
                nn.Linear(STATE_DIM, d_model),
                nn.LayerNorm(d_model),
                nn.SiLU(),
                nn.Linear(d_model, d_model),
            )

            # Learnable VLA decoder queries: [intent_q, speed_risk_q, wp_1..wp_8]
            self.queries = nn.Parameter(torch.randn(1, 2 + N_WAYPOINTS, d_model) * 0.02)
            self.decoder = nn.ModuleList([_CrossAttnBlock(d_model, n_heads, dropout) for _ in range(n_layers)])
            self.out_norm = nn.LayerNorm(d_model)

            # Action & explainable heads
            self.intent_head = nn.Linear(d_model, len(INTENT_CLASSES))
            self.speed_head = nn.Linear(d_model, 1)
            self.risk_head = nn.Linear(d_model, len(RISK_CLASSES))
            # Each waypoint query outputs (dx_residual, y, log_var_x, log_var_y)
            self.wp_head = nn.Linear(d_model, 4)

            anchors = torch.tensor(WAYPOINT_X_ANCHORS, dtype=torch.float32)
            self.register_buffer("x_anchors", anchors)

        def forward(
            self,
            img: "torch.Tensor",
            txt_ids: "torch.Tensor",
            state: "torch.Tensor",
        ) -> Dict[str, "torch.Tensor"]:
            B = img.shape[0]
            vis_feat = self.vision(img)  # (B, D, 6, 10)
            vis_tok = vis_feat.flatten(2).transpose(1, 2) + self.vis_pos  # (B, 60, D)

            # Compact pooled + sequence language tokens (use mean + first 6 active tokens)
            txt_emb = self.tok_emb(txt_ids) + self.txt_pos
            txt_mask = (txt_ids != 0).float().unsqueeze(-1)
            txt_pool = (txt_emb * txt_mask).sum(dim=1, keepdim=True) / txt_mask.sum(dim=1, keepdim=True).clamp(min=1.0)
            txt_tok = self.txt_proj(torch.cat([txt_pool, txt_emb[:, :6, :]], dim=1))  # (B, 7, D)

            st_tok = self.state_enc(state).unsqueeze(1)  # (B, 1, D)
            kv = torch.cat([vis_tok, txt_tok, st_tok], dim=1)  # (B, 68, D)

            q = self.queries.expand(B, -1, -1)
            for blk in self.decoder:
                q = blk(q, kv)
            q = self.out_norm(q)

            intent_logits = self.intent_head(q[:, 0, :])
            speed_kmh = F.softplus(self.speed_head(q[:, 1, :])).squeeze(-1) * 20.0
            speed_kmh = speed_kmh.clamp(0.0, 120.0)
            risk_logits = self.risk_head(q[:, 1, :])

            wp_raw = self.wp_head(q[:, 2:, :])  # (B, 8, 4)
            wp_x = self.x_anchors.unsqueeze(0) + torch.tanh(wp_raw[:, :, 0]) * 3.5
            wp_y = wp_raw[:, :, 1].clamp(-12.0, 12.0)
            wp_xy = torch.stack([wp_x, wp_y], dim=-1)  # (B, 8, 2)
            wp_log_var = wp_raw[:, :, 2:4].clamp(-4.0, 3.0)

            return {
                "intent_logits": intent_logits,
                "speed_kmh": speed_kmh,
                "risk_logits": risk_logits,
                "waypoints_xy": wp_xy,
                "wp_log_var": wp_log_var,
            }


    def compute_vla_loss(
        out: Dict[str, "torch.Tensor"],
        gt_wp: "torch.Tensor",
        gt_speed: "torch.Tensor",
        gt_intent: "torch.Tensor",
        gt_risk: "torch.Tensor",
    ) -> Tuple["torch.Tensor", Dict[str, float]]:
        """Multi-task heteroscedastic waypoint + speed + intent + risk loss."""
        # Heteroscedastic Laplace/Gaussian NLL + Huber for robust trajectory accuracy & calibrated uncertainty
        err = out["waypoints_xy"] - gt_wp
        log_var = out["wp_log_var"]
        inv_var = torch.exp(-log_var)
        nll = 0.5 * (inv_var * (err * err) + log_var).mean()
        huber = F.smooth_l1_loss(out["waypoints_xy"], gt_wp, beta=0.5)
        # Smoothness regularizer on lateral curvature
        if out["waypoints_xy"].shape[1] >= 3:
            d2y = out["waypoints_xy"][:, 2:, 1] - 2.0 * out["waypoints_xy"][:, 1:-1, 1] + out["waypoints_xy"][:, :-2, 1]
            smooth = (d2y * d2y).mean()
        else:
            smooth = torch.tensor(0.0, device=gt_wp.device)

        loss_speed = F.smooth_l1_loss(out["speed_kmh"], gt_speed, beta=3.0) / 10.0
        loss_intent = F.cross_entropy(out["intent_logits"], gt_intent)
        loss_risk = F.cross_entropy(out["risk_logits"], gt_risk)
        total = 1.2 * huber + 0.35 * nll + 0.15 * smooth + 0.6 * loss_speed + 0.5 * loss_intent + 0.25 * loss_risk

        with torch.no_grad():
            dist = torch.linalg.norm(err, dim=-1)  # (B, 8)
            ade = dist.mean().item()
            fde = dist[:, -1].mean().item()
            acc = (out["intent_logits"].argmax(dim=-1) == gt_intent).float().mean().item()
        return total, {
            "loss": float(total.item()),
            "ade_m": ade,
            "fde_m": fde,
            "speed_mae_kmh": float((out["speed_kmh"] - gt_speed).abs().mean().item()),
            "intent_acc": acc,
        }
