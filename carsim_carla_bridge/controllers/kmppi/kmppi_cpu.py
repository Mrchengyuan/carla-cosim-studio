"""Optional C99 CPU rollout accelerator for KMPPIController.

Auto-compiles _kmppi_cpu.c into __pycache__ on first use when a C compiler is
available, giving ~10x-20x faster CPU rollouts with < 1e-13 parity to the pure
NumPy and CuPy GPU implementations. Falls back cleanly to NumPy when unavailable.
"""
import ctypes
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, "_kmppi_cpu.c")
_DLP = ctypes.POINTER(ctypes.c_double)

_LIB = None
_TRIED = False


def _load_lib():
    global _LIB, _TRIED
    if os.environ.get("KMPPI_NO_C_KERNEL"):
        return None
    if _TRIED:
        return _LIB
    _TRIED = True
    if not os.path.isfile(_SRC):
        return None
    try:
        with open(_SRC, "rb") as f:
            digest = hashlib.sha256(f.read()).hexdigest()[:12]
    except OSError:
        return None
    ext = ".dll" if os.name == "nt" else (".dylib" if sys.platform == "darwin" else ".so")
    target = None
    for d in (os.path.join(_HERE, "__pycache__"), tempfile.gettempdir()):
        try:
            os.makedirs(d, exist_ok=True)
            cand = os.path.join(d, "_kmppi_cpu_%s%s" % (digest, ext))
            if os.path.isfile(cand) or os.access(d, os.W_OK):
                target = cand
                break
        except OSError:
            continue
    if target is None:
        return None
    if not os.path.isfile(target):
        cc = next((shutil.which(c) for c in ("gcc", "cc", "clang") if shutil.which(c)), None)
        if cc is None:
            return None
        tmp = "%s.%d.tmp%s" % (target, os.getpid(), ext)
        base_cmd = [cc, "-O3", "-std=c99", "-ffp-contract=off", "-fno-math-errno", "-shared"]
        if os.name != "nt":
            base_cmd.append("-fPIC")
        tail = [_SRC, "-o", tmp] + (["-lm"] if os.name != "nt" else [])
        built = False
        for extra in (["-fopenmp"], []):
            try:
                r = subprocess.run(base_cmd + extra + tail, capture_output=True, timeout=30)
                if r.returncode == 0 and os.path.isfile(tmp):
                    os.replace(tmp, target)
                    built = True
                    break
            except Exception:
                pass
            try:
                os.remove(tmp)
            except OSError:
                pass
        if not built:
            return None
    try:
        lib = ctypes.CDLL(target)
        lib.kmppi_rollout_cpu.argtypes = [
            _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP,
            ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ]
        lib.kmppi_rollout_cpu.restype = None
        lib.kmppi_rollout_fused_cpu.argtypes = [
            _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP,
            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ]
        lib.kmppi_rollout_fused_cpu.restype = None
        _LIB = lib
    except OSError:
        _LIB = None
    return _LIB


class CPURollout:
    """Drop-in C99 replacement for KMPPIController._rollout_cost on BicycleModel."""

    def __init__(self, ctrl, model, cfg, reference_box, recorder=None):
        lib = _load_lib()
        if lib is None:
            raise RuntimeError("C99 KMPPI CPU kernel unavailable")
        self.lib = lib
        self.ctrl = ctrl
        self.model = model
        self.cfg = cfg
        self.box = reference_box
        self.rec = recorder
        self._p = np.empty(28, dtype=np.float64)
        self._bounds = np.empty(4, dtype=np.float64)
        self._M = np.ascontiguousarray(ctrl.interpolation_matrix, dtype=np.float64)
        self._cost = np.empty(ctrl.K, dtype=np.float64)
        self._xy = np.empty((ctrl.T, ctrl.K, 2), dtype=np.float64)

    def _fill_params(self):
        c, m, pv = self.ctrl, self.model, self.model.p
        p = self._p
        p[0] = c.action_dt
        p[1], p[2] = c.actual_action_min[0], c.actual_action_min[1]
        p[3], p[4] = c.actual_action_max[0], c.actual_action_max[1]
        p[5], p[6] = c.rate_weight[0], c.rate_weight[1]
        p[7], p[8], p[9] = m.dt, m.ax_max, m.delta_max
        p[10], p[11], p[12], p[13] = pv.a, pv.b, pv.m, pv.I
        p[14], p[15] = pv.front_lateral_scale, pv.rear_lateral_scale
        p[16], p[17], p[18], p[19] = pv.pac_By, pv.pac_Cy, pv.pac_Dy, pv.pac_Ey
        p[20:26] = self.cfg.Qdiag
        p[26:28] = self.cfg.Rdiag
        return p

    def compute_total_cost_batch(self):
        c = self.ctrl
        K, T, P = c.K, c.T, c.P
        p = self._fill_params()
        raw = c._sample_noise()
        center = c.support_values.reshape(1, P, c.nu)
        ps = np.ascontiguousarray(c._bound_optimizer(center + raw), dtype=np.float64)
        support_noise = ps - center
        nom = np.ascontiguousarray(c.nominal_sequence, dtype=np.float64)
        if c.is_diagonal_sigma:
            nom_w = np.ascontiguousarray(c.lambda_ * nom * c._inv_var_diag.reshape(1, -1), dtype=np.float64)
        else:
            nom_w = np.ascontiguousarray(c.lambda_ * (nom @ c.noise_sigma_inv), dtype=np.float64)
        self._bounds[0], self._bounds[1] = c.optimizer_min[0], c.optimizer_min[1]
        self._bounds[2], self._bounds[3] = c.optimizer_max[0], c.optimizer_max[1]
        x0 = np.ascontiguousarray(c.current_state, dtype=np.float64)
        a0 = np.ascontiguousarray(c.applied_action, dtype=np.float64)
        ref = np.ascontiguousarray(self.box.val[:T], dtype=np.float64)
        record = 1 if (self.rec is not None and self.rec.on) else 0
        if self._cost.shape[0] != K:
            self._cost = np.empty(K, dtype=np.float64)
        if record and self._xy.shape[:2] != (T, K):
            self._xy = np.empty((T, K, 2), dtype=np.float64)

        self.lib.kmppi_rollout_fused_cpu(
            ps.ctypes.data_as(_DLP),
            self._M.ctypes.data_as(_DLP),
            nom.ctypes.data_as(_DLP),
            nom_w.ctypes.data_as(_DLP),
            self._bounds.ctypes.data_as(_DLP),
            x0.ctypes.data_as(_DLP),
            a0.ctypes.data_as(_DLP),
            ref.ctypes.data_as(_DLP),
            p.ctypes.data_as(_DLP),
            self._cost.ctypes.data_as(_DLP),
            self._xy.ctypes.data_as(_DLP) if record else _DLP(),
            int(K), int(T), int(P), record,
        )
        if record:
            xy_copy = self._xy.copy()
            self.rec.xy = [xy_copy[t] for t in range(T)]
        return self._cost.copy(), support_noise

    def __call__(self, perturbed_sequence):
        c = self.ctrl
        K, T = c.K, c.T
        p = self._fill_params()

        seq = np.ascontiguousarray(perturbed_sequence, dtype=np.float64)
        x0 = np.ascontiguousarray(c.current_state, dtype=np.float64)
        a0 = np.ascontiguousarray(c.applied_action, dtype=np.float64)
        ref = np.ascontiguousarray(self.box.val[:T], dtype=np.float64)
        record = 1 if (self.rec is not None and self.rec.on) else 0
        if self._cost.shape[0] != K:
            self._cost = np.empty(K, dtype=np.float64)
        if record and self._xy.shape[:2] != (T, K):
            self._xy = np.empty((T, K, 2), dtype=np.float64)

        self.lib.kmppi_rollout_cpu(
            seq.ctypes.data_as(_DLP),
            x0.ctypes.data_as(_DLP),
            a0.ctypes.data_as(_DLP),
            ref.ctypes.data_as(_DLP),
            p.ctypes.data_as(_DLP),
            self._cost.ctypes.data_as(_DLP),
            self._xy.ctypes.data_as(_DLP) if record else _DLP(),
            int(K), int(T), record,
        )
        if record:
            xy_copy = self._xy.copy()
            self.rec.xy = [xy_copy[t] for t in range(T)]
        return self._cost.copy()


def attach_if_supported(ctrl, model_step_fn, cfg, reference_box):
    """Attach CPURollout to ctrl if model_step_fn is (or wraps) a BicycleModel.step."""
    if not ctrl.input_lifting or _load_lib() is None:
        return False
    rec = None
    step_fn = model_step_fn
    if hasattr(model_step_fn, "step") and hasattr(model_step_fn, "xy") and hasattr(model_step_fn, "on"):
        rec = model_step_fn
        step_fn = model_step_fn.step
    model = getattr(step_fn, "__self__", None)
    if model is None or type(model).__name__ != "BicycleModel":
        return False
    try:
        ctrl._rollout_cost = CPURollout(ctrl, model, cfg, reference_box, rec)
        return True
    except Exception:
        return False
