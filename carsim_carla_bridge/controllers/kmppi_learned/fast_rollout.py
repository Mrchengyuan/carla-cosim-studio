"""LearnedDynamics.rollout_cost_torch（world_model.py，你的整段 KMPPI 推演 + 代价）的加速版：
  - GraphRollout: NVIDIA GPU 上的 CUDA graph 版（权重融合归一化 + 固定显存缓冲 + 快速采样/修正）；
  - CPURollout  : CPU / 非 CUDA graph 路径的快速推演（直接保留最后一次候选位置，省去画线时的第 3 遍重复推演）；
  - accelerate_kmppi: 在不改动原版 kmppi_controller.py 字节的前提下，把慢速 einsum 换成 BLAS 矩阵乘与缓存噪声。

核对：tests/test_offline_kmppi_learned.py 比较代价相对差 < 1e-5、输出差 < 1e-5、画线位置差 < 1e-3 m。
"""
import copy

import numpy as np
import torch
import torch.nn as nn


def accelerate_kmppi(ctrl):
    """Hook fast BLAS matmul sampling, cached noise bank, and fast noise correction onto ctrl."""
    if getattr(ctrl, "_fast_hooks_installed", False):
        return
    ctrl._fast_hooks_installed = True
    cache = {"src": None, "noise": None}
    inv_var = (1.0 / (ctrl.sigma_sqrt_diag ** 2)) if ctrl.is_diagonal_sigma else None

    def sample_noise():
        if ctrl.reuse_antithetic_samples:
            if cache["noise"] is not None and cache["src"] is ctrl.standard_normal_bank:
                return cache["noise"]
            z = ctrl.standard_normal_bank
        else:
            z = ctrl._antithetic_normal(ctrl.K, ctrl.P)
        if ctrl.is_diagonal_sigma:
            out = z * ctrl.sigma_sqrt_diag.reshape(1, 1, -1) + ctrl.noise_mu.reshape(1, 1, -1)
        else:
            out = (z.reshape(-1, ctrl.nu) @ ctrl.chol_factor.T + ctrl.noise_mu).reshape(ctrl.K, ctrl.P, ctrl.nu)
        if ctrl.reuse_antithetic_samples:
            cache["src"] = ctrl.standard_normal_bank
            cache["noise"] = out
        return out

    def sample_perturbed_sequences():
        raw = sample_noise()
        center = ctrl.support_values.reshape(1, ctrl.P, ctrl.nu)
        perturbed_support = ctrl._bound_optimizer(center + raw)
        support_noise = perturbed_support - center
        perturbed_sequence = ctrl._bound_optimizer(np.matmul(ctrl.interpolation_matrix, perturbed_support))
        sequence_noise = perturbed_sequence - ctrl.nominal_sequence.reshape(1, ctrl.T, ctrl.nu)
        return perturbed_sequence, support_noise, sequence_noise

    orig_total = ctrl._compute_total_cost_batch

    def compute_total_cost_batch():
        if ctrl.grad_steps > 0 or ctrl.consistent_temperature:
            return orig_total()
        perturbed_sequence, support_noise, sequence_noise = ctrl._sample_perturbed_sequences()
        if ctrl.is_diagonal_sigma:
            nom_w = (ctrl.lambda_ * ctrl.nominal_sequence * inv_var.reshape(1, -1)).ravel()
        else:
            nom_w = (ctrl.lambda_ * (ctrl.nominal_sequence @ ctrl.noise_sigma_inv)).ravel()
        correction_cost = sequence_noise.reshape(ctrl.K, -1) @ nom_w
        rollout = ctrl._rollout_cost(perturbed_sequence)
        return rollout + correction_cost, support_noise

    ctrl._sample_noise = sample_noise
    ctrl._sample_perturbed_sequences = sample_perturbed_sequences
    ctrl._compute_total_cost_batch = compute_total_cost_batch


def _make_fused_net(wm):
    """Clone wm.net and fold input normalization + output scaling into first/last Linear layers."""
    if not (hasattr(wm, "net") and hasattr(wm.net, "net") and isinstance(wm.net.net, nn.Sequential)):
        return None
    seq = wm.net.net
    if len(seq) < 1 or not isinstance(seq[0], nn.Linear) or not isinstance(seq[-1], nn.Linear):
        return None
    fused = copy.deepcopy(seq).eval()
    with torch.no_grad():
        mean = wm.in_mean.repeat(wm.H)
        std = wm.in_std.repeat(wm.H)
        l0 = fused[0]
        w0_scaled = l0.weight / std.unsqueeze(0)
        l0.bias.copy_(l0.bias - w0_scaled @ mean)
        l0.weight.copy_(w0_scaled)
        ll = fused[-1]
        ll.weight.mul_(wm.out_std.unsqueeze(1))
        ll.bias.mul_(wm.out_std)
    for p in fused.parameters():
        p.requires_grad_(False)
    return fused


def _step_fused(dyn, fused_net, state, action):
    """Exact equivalent of LearnedDynamics._step_torch using fused_net (zero norm/scale kernels)."""
    wm = dyn.wm
    vel = state[:, 3:6]
    cur = torch.cat([vel, action], dim=-1).unsqueeze(1)
    pairs = torch.cat([dyn.hist, cur], dim=1) if wm.H > 1 else cur
    dvel = fused_net(pairs.reshape(state.shape[0], wm.H * 5))
    if wm.H > 1:
        dyn.hist = torch.cat([dyn.hist[:, 1:], cur], dim=1)
    vx, vy, r = vel[:, 0], vel[:, 1], vel[:, 2]
    yaw = state[:, 2]
    cy, sy = torch.cos(yaw), torch.sin(yaw)
    dt = wm.dt
    vx_n = torch.clamp(vx + dvel[:, 0], min=0.0)
    vy_n = vy + dvel[:, 1]
    r_n = r + dvel[:, 2]
    x_n = state[:, 0] + dt * (vx * cy - vy * sy)
    y_n = state[:, 1] + dt * (vx * sy + vy * cy)
    yw = yaw + dt * r
    yaw_n = torch.atan2(torch.sin(yw), torch.cos(yw))
    return torch.stack([x_n, y_n, yaw_n, vx_n, vy_n, r_n], dim=1)


class GraphRollout:
    def __init__(self, dyn, ctrl, ref_box, cfg):
        cp = ctrl.cost_params
        if cp is None or cp.get("race") is not None or cp.get("frenet") or cp.get("Q_boundary") or cp.get("Q_vcap") \
                or ctrl.steer_scale is not None or not ctrl.input_lifting:
            raise ValueError("CUDA graph 版只覆盖车道跟踪的代价（没有边界 / Frenet / 速度上限 / A1 转向缩放）")
        dev = dyn.device
        if dev.type != "cuda":
            raise ValueError("CUDA graph 只能在 NVIDIA 显卡上用")
        accelerate_kmppi(ctrl)
        self.dyn, self.ctrl, self.ref_box = dyn, ctrl, ref_box
        self.K, self.T, self.dt = int(cfg.K), int(cfg.T), float(ctrl.action_dt)
        self._fused = _make_fused_net(dyn.wm)
        f32 = dict(dtype=torch.float32, device=dev)
        self.U = torch.zeros(self.K, self.T, 2, **f32)
        self.s0 = torch.zeros(6, **f32)
        self.a0 = torch.zeros(2, **f32)
        self.ref = torch.zeros(self.T, 6, **f32)
        self.hseed = torch.zeros(max(dyn.H - 1, 0), 5, **f32)
        t = lambda x: torch.from_numpy(np.asarray(x, dtype=np.float32)).to(dev)
        self.a_min, self.a_max = t(ctrl.actual_action_min), t(ctrl.actual_action_max)
        self.rw, self.Q, self.R = t(ctrl.rate_weight), t(cp["Q"]), t(cp["R"])
        # Pinned CPU staging buffers for faster H2D copy
        self._U_pin = torch.empty(self.K, self.T, 2, dtype=torch.float32, pin_memory=True)
        self._cost_pin = torch.empty(self.K, dtype=torch.float32, pin_memory=True)
        self._graph = torch.cuda.CUDAGraph()
        with torch.no_grad():
            side = torch.cuda.Stream()
            side.wait_stream(torch.cuda.current_stream())
            with torch.cuda.stream(side):
                for _ in range(3):   # 热身：cuBLAS / 内存池在录制前先建好
                    self._run()
            torch.cuda.current_stream().wait_stream(side)
            torch.cuda.synchronize()
            with torch.cuda.graph(self._graph):
                self._cost, self._xy = self._run()

    def _run(self):
        dyn, K = self.dyn, self.K
        st = self.s0.reshape(1, -1).repeat(K, 1)
        act = self.a0.reshape(1, -1).repeat(K, 1)
        dyn.hist = self.hseed.unsqueeze(0).repeat(K, 1, 1)   # begin_rollout(K)：每条候选从同一份真实历史开始
        cost = torch.zeros(K, device=self.U.device)
        xy = []
        fused = self._fused
        for t in range(self.T):
            u = self.U[:, t, :]
            act = dyn._lift(act, u, st, self.dt, self.a_min, self.a_max, None)
            cost = cost + (u * u * self.rw).sum(1)
            st = _step_fused(dyn, fused, st, act) if fused is not None else dyn._step_torch(st, act)
            r = self.ref[t]
            dyaw = st[:, 2] - r[2]
            yaw_err = torch.atan2(torch.sin(dyaw), torch.cos(dyaw))
            err = torch.stack([st[:, 0] - r[0], st[:, 1] - r[1], yaw_err, st[:, 3] - r[3], st[:, 4] - r[4], st[:, 5] - r[5]], dim=1)
            cost = cost + (err * err * self.Q).sum(1) + (act * act * self.R).sum(1)
            xy.append(st[:, :2])
        return cost, torch.stack(xy, dim=1)

    def __call__(self, seq):
        """KMPPIController._rollout_cost 的替身：(K, T, 2) 导数动作序列 → (K,) 代价（float64 numpy）。"""
        dyn, ctrl = self.dyn, self.ctrl
        self._U_pin.numpy()[...] = seq
        self.U.copy_(self._U_pin, non_blocking=True)
        self.s0.copy_(torch.from_numpy(np.asarray(ctrl.current_state, dtype=np.float32)), non_blocking=True)
        self.a0.copy_(torch.from_numpy(np.asarray(ctrl.applied_action, dtype=np.float32)), non_blocking=True)
        self.ref.copy_(torch.from_numpy(np.ascontiguousarray(self.ref_box.val, dtype=np.float32)), non_blocking=True)
        if dyn.H > 1:
            self.hseed.copy_(torch.from_numpy(np.ascontiguousarray(dyn._hist_seed, dtype=np.float32)), non_blocking=True)
        self._graph.replay()
        self._cost_pin.copy_(self._cost, non_blocking=False)
        return self._cost_pin.numpy().astype(np.float64)

    def positions(self):
        """最近一次重放里每条候选每步的位置 (K, T, 2)，float64 numpy。"""
        return self._xy.cpu().numpy().astype(np.float64)


class CPURollout:
    """Fast CPU / non-graph rollout that fuses normalization and records candidate xy in-pass
    (eliminating the redundant 3rd neural-network replay in controller._replay())."""

    def __init__(self, dyn, ctrl, ref_box, cfg):
        cp = ctrl.cost_params
        if cp is None or cp.get("race") is not None or cp.get("frenet") or cp.get("Q_boundary") or cp.get("Q_vcap") \
                or ctrl.steer_scale is not None or not ctrl.input_lifting:
            raise ValueError("CPURollout 仅覆盖车道跟踪代价")
        accelerate_kmppi(ctrl)
        self.dyn, self.ctrl, self.ref_box = dyn, ctrl, ref_box
        self.K, self.T, self.dt = int(cfg.K), int(cfg.T), float(ctrl.action_dt)
        self.dev = dyn.device
        self._fused = _make_fused_net(dyn.wm)
        t = lambda x: torch.from_numpy(np.asarray(x, dtype=np.float32)).to(self.dev)
        self.a_min, self.a_max = t(ctrl.actual_action_min), t(ctrl.actual_action_max)
        self.rw, self.Q, self.R = t(ctrl.rate_weight), t(cp["Q"]), t(cp["R"])
        self.record_xy = False
        self._xy = None

    def __call__(self, seq):
        dyn, ctrl = self.dyn, self.ctrl
        U = torch.from_numpy(np.ascontiguousarray(seq, dtype=np.float32)).to(self.dev)
        s0 = torch.from_numpy(np.asarray(ctrl.current_state, dtype=np.float32)).to(self.dev)
        a0 = torch.from_numpy(np.asarray(ctrl.applied_action, dtype=np.float32)).to(self.dev)
        ref = torch.from_numpy(np.ascontiguousarray(self.ref_box.val, dtype=np.float32)).to(self.dev)
        K = U.shape[0]
        st = s0.reshape(1, -1).repeat(K, 1)
        act = a0.reshape(1, -1).repeat(K, 1)
        dyn.begin_rollout(K)
        cost = torch.zeros(K, device=self.dev)
        xy = [] if self.record_xy else None
        fused = self._fused
        with torch.no_grad():
            for t in range(self.T):
                u = U[:, t, :]
                act = dyn._lift(act, u, st, self.dt, self.a_min, self.a_max, None)
                cost = cost + (u * u * self.rw).sum(1)
                st = _step_fused(dyn, fused, st, act) if fused is not None else dyn._step_torch(st, act)
                r = ref[t]
                dyaw = st[:, 2] - r[2]
                yaw_err = torch.atan2(torch.sin(dyaw), torch.cos(dyaw))
                err = torch.stack([st[:, 0] - r[0], st[:, 1] - r[1], yaw_err, st[:, 3] - r[3], st[:, 4] - r[4], st[:, 5] - r[5]], dim=1)
                cost = cost + (err * err * self.Q).sum(1) + (act * act * self.R).sum(1)
                if xy is not None:
                    xy.append(st[:, :2])
            if xy is not None:
                self._xy = torch.stack(xy, dim=1)
        return cost.cpu().numpy().astype(np.float64)

    def positions(self):
        return self._xy.cpu().numpy().astype(np.float64) if self._xy is not None else None
