"""KMPPI 的 GPU 推演：K 条候选的 T 步推演和代价（KMPPIController._rollout_cost，占每次计算的绝大部分时间）
放到一个 CUDA 核里，一个线程一条候选。其余（采样、RBF 插值、权重和自适应温度）还是原来的 numpy 代码，
只是 RBF 插值 einsum("tp,kpu->ktu") 换成等价的矩阵乘（快十几倍，差 ~1e-15）。

核里的预测模型和代价与 prediction_model.BicycleModel.step、kmppi_controller.build_kmppi 的 time_cost 逐行对应，
双精度、不做乘加合并（--fmad=false）、运算顺序相同：和 CPU 版的差别只来自 GPU 的 sin / cos / atan2
（与 CPU 的数学库差最后一两位），代价的相对差 ~1e-15（tests/test_offline_kmppi_gpu.py 核对）。

需要 NVIDIA 显卡和 CuPy（pip install cupy-cuda12x）；没有时 available() 给出原因，控制器用 CPU 版。
"""
import os

import numpy as np

_KERNEL = r"""
__device__ double pac(double alpha, double B, double C, double D, double E) {
  double Ba = B * alpha;
  return D * sin(C * atan(Ba - E * (Ba - atan(Ba))));
}
__device__ double clip(double v, double lo, double hi) { return fmin(fmax(v, lo), hi); }

extern "C" __global__ void rollout(const double* seq, const double* x0, const double* a0, const double* ref,
                                   const double* p, double* cost, double* xy, int K, int T, int record) {
  __shared__ double sp[28];
  __shared__ double sref[64 * 6];
  if (threadIdx.x < 28) sp[threadIdx.x] = p[threadIdx.x];
  const int ref_n = T <= 64 ? T * 6 : 0;
  for (int i = threadIdx.x; i < ref_n; i += blockDim.x) sref[i] = ref[i];
  __syncthreads();

  int k = blockDim.x * blockIdx.x + threadIdx.x;
  if (k >= K) return;
  // sp: action_dt, act_min0, act_min1, act_max0, act_max1, rate_w0, rate_w1,
  //     dt, ax_max, delta_max, a, b, m, I, fls, rls, By, Cy, Dy, Ey, Q0..Q5, R0, R1
  const double adt = sp[0], dt = sp[7], ax_max = sp[8], delta_max = sp[9], a = sp[10], b = sp[11], m = sp[12], I = sp[13];
  double X = x0[0], Y = x0[1], yaw = x0[2], vx0 = x0[3], vy = x0[4], r = x0[5];
  double act0 = a0[0], act1 = a0[1], c = 0.0;
  const double* ref_src = ref_n ? sref : ref;
  for (int t = 0; t < T; ++t) {
    const double u0 = seq[(k * T + t) * 2], u1 = seq[(k * T + t) * 2 + 1];
    // input lifting (KMPPIController._rollout_cost)
    act0 = clip(act0 + adt * u0, sp[1], sp[3]);
    act1 = clip(act1 + adt * u1, sp[2], sp[4]);
    c = c + (u0 * u0 * sp[5] + u1 * u1 * sp[6]);
    // BicycleModel.step
    const double vx = fmax(vx0, 0.5);
    const double ax = clip(act0, -ax_max, ax_max), delta = clip(act1, -delta_max, delta_max);
    const double alpha_f = delta - atan2(vy + a * r, vx);
    const double alpha_r = -atan2(vy - b * r, vx);
    const double Fy_f = 2.0 * sp[14] * pac(alpha_f, sp[16], sp[17], sp[18], sp[19]);
    const double Fy_r = 2.0 * sp[15] * pac(alpha_r, sp[16], sp[17], sp[18], sp[19]);
    const double Fx = m * ax;
    const double cd = cos(delta), sd = sin(delta);
    const double vx_dot = (Fx - Fy_f * sd + m * vy * r) / m;
    const double vy_dot = (Fy_f * cd + Fy_r - m * vx * r) / m;
    const double r_dot = (a * Fy_f * cd - b * Fy_r) / I;
    const double cy = cos(yaw), sy = sin(yaw);
    const double x_dot = vx * cy - vy * sy;
    const double y_dot = vx * sy + vy * cy;
    X = X + dt * x_dot;
    Y = Y + dt * y_dot;
    const double yw = yaw + dt * r;
    yaw = atan2(sin(yw), cos(yw));
    vx0 = fmax(vx + dt * vx_dot, 0.0);
    vy = vy + dt * vy_dot;
    r = r + dt * r_dot;
    if (record) { xy[(k * T + t) * 2] = X; xy[(k * T + t) * 2 + 1] = Y; }
    // time_cost (build_kmppi)
    const double* rf = ref_src + t * 6;
    const double d2 = yaw - rf[2];
    const double e0 = X - rf[0], e1 = Y - rf[1], e2 = atan2(sin(d2), cos(d2)), e3 = vx0 - rf[3], e4 = vy - rf[4], e5 = r - rf[5];
    const double sq = e0 * e0 * sp[20] + e1 * e1 * sp[21] + e2 * e2 * sp[22] + e3 * e3 * sp[23] + e4 * e4 * sp[24] + e5 * e5 * sp[25];
    c = c + (sq + (act0 * act0 * sp[26] + act1 * act1 * sp[27]));
  }
  cost[k] = c;
}
"""

_FUSED_KERNEL = r"""
__device__ double pac_f(double alpha, double B, double C, double D, double E) {
  double Ba = B * alpha;
  return D * sin(C * atan(Ba - E * (Ba - atan(Ba))));
}
__device__ double clip_f(double v, double lo, double hi) { return fmin(fmax(v, lo), hi); }

extern "C" __global__ void rollout_fused(const double* raw, const double* M, const double* step,
                                         const double* p, double* cost, double* xy,
                                         int K, int T, int P, int record) {
  __shared__ double sp[32];
  __shared__ double sM[64 * 16];
  __shared__ double sstep[8 + 32 + 64 * 10];
  const int mp_n = T * P;
  const int step_n = 8 + 2 * P + 10 * T;
  if (threadIdx.x < 32) sp[threadIdx.x] = p[threadIdx.x];
  for (int i = threadIdx.x; i < mp_n; i += blockDim.x) sM[i] = M[i];
  for (int i = threadIdx.x; i < step_n; i += blockDim.x) sstep[i] = step[i];
  __syncthreads();

  int k = blockDim.x * blockIdx.x + threadIdx.x;
  if (k >= K) return;

  const double* sx0 = sstep;
  const double* sa0 = sstep + 6;
  const double* scenter = sstep + 8;
  const double* snom = scenter + 2 * P;
  const double* snom_w = snom + 2 * T;
  const double* sref = snom_w + 2 * T;

  const double umin0 = sp[28], umin1 = sp[29], umax0 = sp[30], umax1 = sp[31];
  double ps0[16], ps1[16];
  const double* rk = raw + (k * P) * 2;
  for (int j = 0; j < P; ++j) {
    ps0[j] = clip_f(scenter[j * 2] + rk[j * 2], umin0, umax0);
    ps1[j] = clip_f(scenter[j * 2 + 1] + rk[j * 2 + 1], umin1, umax1);
  }

  const double adt = sp[0], dt = sp[7], ax_max = sp[8], delta_max = sp[9], a = sp[10], b = sp[11], m = sp[12], I = sp[13];
  double X = sx0[0], Y = sx0[1], yaw = sx0[2], vx0 = sx0[3], vy = sx0[4], r = sx0[5];
  double act0 = sa0[0], act1 = sa0[1], c = 0.0, corr = 0.0;
  for (int t = 0; t < T; ++t) {
    const double* mt = sM + t * P;
    double u0 = 0.0, u1 = 0.0;
    for (int j = 0; j < P; ++j) {
      const double w = mt[j];
      u0 = u0 + w * ps0[j];
      u1 = u1 + w * ps1[j];
    }
    u0 = clip_f(u0, umin0, umax0);
    u1 = clip_f(u1, umin1, umax1);
    corr = corr + ((u0 - snom[t * 2]) * snom_w[t * 2] + (u1 - snom[t * 2 + 1]) * snom_w[t * 2 + 1]);
    // input lifting (KMPPIController._rollout_cost)
    act0 = clip_f(act0 + adt * u0, sp[1], sp[3]);
    act1 = clip_f(act1 + adt * u1, sp[2], sp[4]);
    c = c + (u0 * u0 * sp[5] + u1 * u1 * sp[6]);
    // BicycleModel.step
    const double vx = fmax(vx0, 0.5);
    const double ax = clip_f(act0, -ax_max, ax_max), delta = clip_f(act1, -delta_max, delta_max);
    const double alpha_f = delta - atan2(vy + a * r, vx);
    const double alpha_r = -atan2(vy - b * r, vx);
    const double Fy_f = 2.0 * sp[14] * pac_f(alpha_f, sp[16], sp[17], sp[18], sp[19]);
    const double Fy_r = 2.0 * sp[15] * pac_f(alpha_r, sp[16], sp[17], sp[18], sp[19]);
    const double Fx = m * ax;
    const double cd = cos(delta), sd = sin(delta);
    const double vx_dot = (Fx - Fy_f * sd + m * vy * r) / m;
    const double vy_dot = (Fy_f * cd + Fy_r - m * vx * r) / m;
    const double r_dot = (a * Fy_f * cd - b * Fy_r) / I;
    const double cy = cos(yaw), sy = sin(yaw);
    const double x_dot = vx * cy - vy * sy;
    const double y_dot = vx * sy + vy * cy;
    X = X + dt * x_dot;
    Y = Y + dt * y_dot;
    const double yw = yaw + dt * r;
    yaw = atan2(sin(yw), cos(yw));
    vx0 = fmax(vx + dt * vx_dot, 0.0);
    vy = vy + dt * vy_dot;
    r = r + dt * r_dot;
    if (record) { xy[(k * T + t) * 2] = X; xy[(k * T + t) * 2 + 1] = Y; }
    // time_cost (build_kmppi)
    const double* rf = sref + t * 6;
    const double d2 = yaw - rf[2];
    const double e0 = X - rf[0], e1 = Y - rf[1], e2 = atan2(sin(d2), cos(d2)), e3 = vx0 - rf[3], e4 = vy - rf[4], e5 = r - rf[5];
    const double sq = e0 * e0 * sp[20] + e1 * e1 * sp[21] + e2 * e2 * sp[22] + e3 * e3 * sp[23] + e4 * e4 * sp[24] + e5 * e5 * sp[25];
    c = c + (sq + (act0 * act0 * sp[26] + act1 * act1 * sp[27]));
  }
  cost[k] = c + corr;
}
"""

_cp = None
_why = None


def available():
    """(True, 显卡名) 或 (False, 原因)。"""
    global _cp, _why
    if _cp is None and _why is None:
        if not os.environ.get("CUDA_PATH") and os.path.isdir("/usr/local/cuda"):
            os.environ["CUDA_PATH"] = "/usr/local/cuda"   # CuPy 编译核时要找 CUDA 头文件
        try:
            import cupy
            n = cupy.cuda.runtime.getDeviceCount()
            if n < 1:
                raise RuntimeError("没有 NVIDIA 显卡")
            _cp = cupy
        except Exception as e:   # noqa: BLE001 (没装 CuPy、没有驱动、没有显卡)
            _why = "%s: %s" % (type(e).__name__, str(e).splitlines()[0] if str(e) else "")
    if _cp is None:
        return False, _why
    name = _cp.cuda.runtime.getDeviceProperties(0)["name"]
    return True, name.decode() if isinstance(name, bytes) else name


def _pinned_array(cp, shape, dtype=np.float64):
    n = int(np.prod(shape))
    nbytes = n * np.dtype(dtype).itemsize
    mem = cp.cuda.alloc_pinned_memory(nbytes)
    arr = np.frombuffer(mem, dtype=dtype, count=n).reshape(shape)
    return mem, arr


class GPURollout:
    """替换 ctrl._rollout_cost（及 _compute_total_cost_batch / _sample_perturbed_sequences）：
    RBF 插值、限幅、噪声修正与推演全部融合到单个 CUDA 核，配合锁页缓冲一次打包传输。"""

    def __init__(self, ctrl, model, cfg, reference_box, recorder=None):
        ok, why = available()
        if not ok:
            raise RuntimeError("GPU 不可用：%s" % why)
        cp = _cp
        if not ctrl.input_lifting:
            raise ValueError("GPU 推演只实现了 input lifting（build_kmppi 的设置）")
        self.cp, self.ctrl, self.box, self.rec = cp, ctrl, reference_box, recorder
        pv = model.p
        prm = [ctrl.action_dt, *ctrl.actual_action_min, *ctrl.actual_action_max, *ctrl.rate_weight,
               model.dt, model.ax_max, model.delta_max, pv.a, pv.b, pv.m, pv.I, pv.front_lateral_scale,
               pv.rear_lateral_scale, pv.pac_By, pv.pac_Cy, pv.pac_Dy, pv.pac_Ey, *cfg.Qdiag, *cfg.Rdiag,
               *ctrl.optimizer_min, *ctrl.optimizer_max]
        assert len(prm) == 32, len(prm)
        self.p = cp.asarray(np.asarray(prm, dtype=np.float64))
        self.kernel = cp.RawKernel(_KERNEL, "rollout", options=("--fmad=false",))
        self.fused_kernel = cp.RawKernel(_FUSED_KERNEL, "rollout_fused", options=("--fmad=false",))
        K, T, P, nu = ctrl.K, ctrl.T, ctrl.P, ctrl.nu
        self.cost = cp.empty(K, dtype=np.float64)
        self.xy = cp.empty((K, T, 2), dtype=np.float64)
        self.d_seq = cp.empty((K, T, nu), dtype=np.float64)
        self.d_x0 = cp.empty(6, dtype=np.float64)
        self.d_a0 = cp.empty(2, dtype=np.float64)
        self.d_ref = cp.empty((T, 6), dtype=np.float64)
        self.d_M = cp.asarray(np.ascontiguousarray(ctrl.interpolation_matrix, dtype=np.float64))
        step_len = 8 + 2 * P + 10 * T
        self.d_step = cp.empty(step_len, dtype=np.float64)
        # Keep references to pinned allocations so memory stays alive for the views.
        self._pin_step, self.h_step = _pinned_array(cp, (step_len,))
        self._pin_cost, self.h_cost = _pinned_array(cp, (K,))
        self._pin_xy, self.h_xy = _pinned_array(cp, (K, T, 2))
        self._sn_buf = np.empty((K, P, nu), dtype=np.float64)
        self._d_raw_src = None
        self.d_raw = None
        ctrl._sample_perturbed_sequences = self._sample
        self._can_fuse = bool(ctrl.reuse_antithetic_samples and ctrl.is_diagonal_sigma
                              and nu == 2 and P <= 16 and T <= 64)
        if not self._can_fuse:
            self.compute_total_cost_batch = None

    def _ensure_raw(self):
        c = self.ctrl
        raw_cpu = c._sample_noise()
        if self.d_raw is None or self._d_raw_src is not raw_cpu:
            self.d_raw = self.cp.asarray(np.ascontiguousarray(raw_cpu, dtype=np.float64))
            self._d_raw_src = raw_cpu
        return raw_cpu

    def _sample(self):
        """KMPPIController._sample_perturbed_sequences，插值用 matmul（BLAS）代替 einsum。"""
        c = self.ctrl
        raw = c._sample_noise()                                     # (K,P,nu)
        center = c.support_values.reshape(1, c.P, c.nu)
        perturbed_support = c._bound_optimizer(center + raw)
        support_noise = perturbed_support - center
        perturbed_sequence = c._bound_optimizer(np.matmul(c.interpolation_matrix, perturbed_support))  # (K,T,nu)
        sequence_noise = perturbed_sequence - c.nominal_sequence.reshape(1, c.T, c.nu)
        return perturbed_sequence, support_noise, sequence_noise

    def compute_total_cost_batch(self):
        c = self.ctrl
        K, T, P = c.K, c.T, c.P
        raw_cpu = self._ensure_raw()
        center_cpu = c.support_values.reshape(1, P, 2)

        # Pack all per-call inputs (x0, a0, center, nom, nom_w, ref) into one pinned 2.8 KB H2D transfer.
        hs = self.h_step
        hs[0:6] = c.current_state
        hs[6:8] = c.applied_action
        i1 = 8 + 2 * P
        i2 = i1 + 2 * T
        i3 = i2 + 2 * T
        hs[8:i1] = c.support_values.ravel()
        hs[i1:i2] = c.nominal_sequence.ravel()
        hs[i2:i3] = (c.lambda_ * c.nominal_sequence * c._inv_var_diag.reshape(1, -1)).ravel()
        hs[i3:] = self.box.val[:T].ravel()
        self.d_step.set(hs)

        record = bool(self.rec is not None and self.rec.on)
        threads = 128
        self.fused_kernel(((K + threads - 1) // threads,), (threads,),
                          (self.d_raw, self.d_M, self.d_step, self.p,
                           self.cost, self.xy, np.int32(K), np.int32(T), np.int32(P), np.int32(record)))

        # Overlap CPU support_noise calculation with GPU kernel execution before D2H sync.
        np.add(center_cpu, raw_cpu, out=self._sn_buf)
        np.clip(self._sn_buf, c.optimizer_min, c.optimizer_max, out=self._sn_buf)
        np.subtract(self._sn_buf, center_cpu, out=self._sn_buf)

        self.cost.get(out=self.h_cost)
        total_cost = self.h_cost.copy()
        if record:
            self.xy.get(out=self.h_xy)
            xy = self.h_xy.copy()
            self.rec.xy = [xy[:, t, :] for t in range(T)]
        return total_cost, self._sn_buf

    def __call__(self, perturbed_sequence):
        c = self.ctrl
        K, T = c.K, c.T
        record = bool(self.rec is not None and self.rec.on)
        self.d_seq.set(np.ascontiguousarray(perturbed_sequence, dtype=np.float64))
        self.d_x0.set(np.asarray(c.current_state, dtype=np.float64))
        self.d_a0.set(np.asarray(c.applied_action, dtype=np.float64))
        self.d_ref.set(np.ascontiguousarray(self.box.val[:T], dtype=np.float64))
        threads = 128
        self.kernel(((K + threads - 1) // threads,), (threads,),
                    (self.d_seq, self.d_x0, self.d_a0, self.d_ref, self.p,
                     self.cost, self.xy, np.int32(K), np.int32(T), np.int32(record)))
        if record:
            self.xy.get(out=self.h_xy)
            xy = self.h_xy.copy()
            self.rec.xy = [xy[:, t, :] for t in range(T)]
        self.cost.get(out=self.h_cost)
        return self.h_cost.copy()
