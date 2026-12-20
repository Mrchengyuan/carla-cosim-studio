"""Optional C99 accelerator for ALiLQR.solve() on topo_nmpc._Problem.

Auto-compiles _nmpc_fast.c into __pycache__ (or tempdir if read-only) on first
use when a C compiler (gcc/cc/clang) is available. Returns None if unavailable
or if a custom problem shape exceeds the C kernel limits, so ALiLQR falls back
transparently to the vectorized pure-NumPy solver.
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
_SRC = os.path.join(_HERE, "_nmpc_fast.c")
_DLP = ctypes.POINTER(ctypes.c_double)

_LIB = None
_TRIED = False


class _NmpcSpec(ctypes.Structure):
    _fields_ = [
        ("m", ctypes.c_double), ("I", ctypes.c_double), ("a", ctypes.c_double),
        ("b", ctypes.c_double), ("L", ctypes.c_double),
        ("By", ctypes.c_double), ("Cy", ctypes.c_double), ("Ey", ctypes.c_double),
        ("D_ratio", ctypes.c_double), ("front_scale", ctypes.c_double), ("rear_scale", ctypes.c_double),
        ("tau_delta", ctypes.c_double), ("tau_ax", ctypes.c_double), ("g", ctypes.c_double),
        ("Df_eff", ctypes.c_double), ("Dr_eff", ctypes.c_double),
        ("dt_mpc", ctypes.c_double), ("eps_fd", ctypes.c_double), ("clear_smooth", ctypes.c_double),
        ("ax_max", ctypes.c_double), ("ax_min", ctypes.c_double),
        ("delta_max", ctypes.c_double), ("delta_rate_max", ctypes.c_double),
        ("g_lim", ctypes.c_double), ("half_w", ctypes.c_double),
        ("front", ctypes.c_double), ("rear", ctypes.c_double),
        ("lane_margin", ctypes.c_double), ("stop_margin", ctypes.c_double), ("stop_s", ctypes.c_double),
        ("has_stop", ctypes.c_int),
        ("w_epsi", ctypes.c_double), ("w_v", ctypes.c_double), ("w_ay", ctypes.c_double),
        ("w_ax", ctypes.c_double), ("w_jerk", ctypes.c_double),
        ("w_drate", ctypes.c_double), ("w_delta", ctypes.c_double),
        ("w_ey_t", ctypes.c_double), ("w_epsi_t", ctypes.c_double), ("w_v_t", ctypes.c_double),
        ("mu_max", ctypes.c_double), ("mu_grow", ctypes.c_double), ("reg0", ctypes.c_double),
        ("H", ctypes.c_int), ("N", ctypes.c_int), ("M", ctypes.c_int), ("n_obs", ctypes.c_int),
        ("n_circles", ctypes.c_int), ("nc", ctypes.c_int), ("ncT", ctypes.c_int),
        ("iters", ctypes.c_int), ("nominal", ctypes.c_int),
        ("path_s", _DLP), ("path_kap", _DLP), ("path_n", ctypes.c_int),
        ("path_s0", ctypes.c_double), ("path_inv_ds", ctypes.c_double), ("path_uniform", ctypes.c_int),
        ("vref_s", _DLP), ("vref_v", _DLP), ("vref_n", ctypes.c_int),
        ("vref_s0", ctypes.c_double), ("vref_inv_ds", ctypes.c_double), ("vref_uniform", ctypes.c_int),
        ("targets", _DLP), ("vscale", _DLP), ("w_ey", _DLP),
        ("left_b", _DLP), ("right_b", _DLP), ("circ", _DLP),
        ("os", _DLP), ("od", _DLP),
        ("oA", _DLP), ("oB", _DLP), ("ahead", _DLP), ("ohd", _DLP),
        ("clearance", _DLP), ("ohs", _DLP), ("olat", _DLP), ("gfix", _DLP), ("gtime", _DLP),
    ]


def _load_lib():
    global _LIB, _TRIED
    if _TRIED:
        return _LIB
    _TRIED = True
    if os.environ.get("NMPC_NO_C_KERNEL") or not os.path.isfile(_SRC):
        return None
    try:
        with open(_SRC, "rb") as f:
            digest = hashlib.sha256(f.read()).hexdigest()[:12]
    except OSError:
        return None
    ext = ".dll" if os.name == "nt" else (".dylib" if sys.platform == "darwin" else ".so")
    cache_dirs = [os.path.join(_HERE, "__pycache__"), tempfile.gettempdir()]
    target = None
    for d in cache_dirs:
        try:
            os.makedirs(d, exist_ok=True)
            cand = os.path.join(d, "_nmpc_fast_%s%s" % (digest, ext))
            if os.path.isfile(cand):
                target = cand
                break
            if os.access(d, os.W_OK):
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
        cmd = [cc, "-O3", "-std=c99", "-fno-math-errno", "-shared"]
        if os.name != "nt":
            cmd.append("-fPIC")
        cmd += [_SRC, "-o", tmp]
        if os.name != "nt":
            cmd.append("-lm")
        try:
            r = subprocess.run(cmd, capture_output=True, timeout=30)
            if r.returncode != 0 or not os.path.isfile(tmp):
                try:
                    os.remove(tmp)
                except OSError:
                    pass
                return None
            os.replace(tmp, target)
        except Exception:
            try:
                os.remove(tmp)
            except OSError:
                pass
            return None
    try:
        lib = ctypes.CDLL(target)
        lib.nmpc_solve_batch.argtypes = [
            ctypes.POINTER(_NmpcSpec),
            _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP,
        ]
        lib.nmpc_solve_batch.restype = ctypes.c_int
        lib.nmpc_rollout_batch.argtypes = [ctypes.POINTER(_NmpcSpec), _DLP, _DLP, _DLP]
        lib.nmpc_rollout_batch.restype = ctypes.c_int
        lib.nmpc_total_cost_batch.argtypes = [
            ctypes.POINTER(_NmpcSpec),
            _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP, _DLP,
        ]
        lib.nmpc_total_cost_batch.restype = ctypes.c_int
        _LIB = lib
    except OSError:
        _LIB = None
    return _LIB


def _c_arr(a):
    arr = np.ascontiguousarray(a, dtype=np.float64)
    return arr, arr.ctypes.data_as(_DLP)


def _is_uniform(xs):
    if len(xs) < 2:
        return 1, float(xs[0]) if len(xs) else 0.0, 1.0
    dx = float(xs[1] - xs[0])
    if dx <= 0.0:
        return 0, 0.0, 1.0
    if len(xs) == 2 or np.allclose(np.diff(xs), dx, rtol=0.0, atol=1e-9):
        return 1, float(xs[0]), 1.0 / dx
    return 0, 0.0, 1.0


def _build_spec(solver, prob, H, N, nc, ncT, eps_fd=1e-5):
    if not hasattr(prob, "_c_params"):
        return None, None
    cp = prob._c_params()
    if cp is None or nc > 256 or N > 128 or len(prob.circ) > 8:
        return None, None

    v = prob.veh
    Df, Dr = v.axle_peak()
    keep = []

    def pin(a):
        arr, ptr = _c_arr(a)
        keep.append(arr)
        return ptr

    path_s_arr, path_s_p = _c_arr(cp["path_s"])
    keep.append(path_s_arr)
    path_kap_p = pin(cp["path_kap"])
    p_uni, p_s0, p_inv = _is_uniform(path_s_arr)

    vref_s_arr, vref_s_p = _c_arr(prob.vref_s)
    keep.append(vref_s_arr)
    vref_v_p = pin(prob.vref_v)
    v_uni, v_s0, v_inv = _is_uniform(vref_s_arr)

    spec = _NmpcSpec(
        m=float(v.m), I=float(v.I), a=float(v.a), b=float(v.b), L=float(v.L),
        By=float(v.By), Cy=float(v.Cy), Ey=float(v.Ey), D_ratio=float(v.D_ratio),
        front_scale=float(v.front_scale), rear_scale=float(v.rear_scale),
        tau_delta=float(v.tau_delta), tau_ax=float(v.tau_ax), g=float(v.g),
        Df_eff=float(Df * v.front_scale), Dr_eff=float(Dr * v.rear_scale),
        dt_mpc=float(cp["dt_mpc"]), eps_fd=float(eps_fd), clear_smooth=float(cp["clear_smooth"]),
        ax_max=float(cp["ax_max"]), ax_min=float(cp["ax_min"]),
        delta_max=float(cp["delta_max"]), delta_rate_max=float(cp["delta_rate_max"]),
        g_lim=float(cp["g_lim"]), half_w=float(prob.half_w),
        front=float(prob.front), rear=float(prob.rear),
        lane_margin=float(cp["lane_margin"]), stop_margin=float(cp["stop_margin"]),
        stop_s=float(prob.stop_s) if prob.stop_s is not None else 0.0,
        has_stop=1 if prob.stop_s is not None else 0,
        w_epsi=float(cp["w_epsi"]), w_v=float(cp["w_v"]), w_ay=float(cp["w_ay"]),
        w_ax=float(cp["w_ax"]), w_jerk=float(cp["w_jerk"]),
        w_drate=float(cp["w_drate"]), w_delta=float(cp["w_delta"]),
        w_ey_t=float(cp["w_ey_t"]), w_epsi_t=float(cp["w_epsi_t"]), w_v_t=float(cp["w_v_t"]),
        mu_max=float(solver.mu_max), mu_grow=float(solver.mu_grow), reg0=float(solver.reg0),
        H=int(H), N=int(N), M=int(prob.os.shape[1]), n_obs=int(prob.n_obs),
        n_circles=int(len(prob.circ)), nc=int(nc), ncT=int(ncT),
        iters=int(solver.iters), nominal=1 if prob.nominal else 0,
        path_s=path_s_p, path_kap=path_kap_p, path_n=int(len(path_s_arr)),
        path_s0=p_s0, path_inv_ds=p_inv, path_uniform=p_uni,
        vref_s=vref_s_p, vref_v=vref_v_p, vref_n=int(len(vref_s_arr)),
        vref_s0=v_s0, vref_inv_ds=v_inv, vref_uniform=v_uni,
        targets=pin(prob.targets), vscale=pin(prob.vscale), w_ey=pin(prob.w_ey),
        left_b=pin(prob.left_b), right_b=pin(prob.right_b), circ=pin(prob.circ),
        os=pin(prob.os), od=pin(prob.od),
        oA=pin(prob.oA), oB=pin(prob.oB), ahead=pin(prob.ahead), ohd=pin(prob.ohd),
        clearance=pin(prob.clearance), ohs=pin(prob.ohs), olat=pin(prob.olat),
        gfix=pin(prob.gfix), gtime=pin(prob.gtime),
    )
    return spec, keep


def rollout_fast(solver, prob, x0, U):
    lib = _load_lib()
    if lib is None or x0.shape[-1] != 9 or U.shape[-1] != 2:
        return None
    H, N = U.shape[:2]
    nc = prob.nc if hasattr(prob, "nc") else 10
    spec, keep = _build_spec(solver, prob, H, N, nc, max(1, nc - 6))
    if spec is None:
        return None
    x0_c = np.ascontiguousarray(np.broadcast_to(x0, (H, 9)), dtype=np.float64)
    U_c = np.ascontiguousarray(U, dtype=np.float64)
    X_c = np.empty((H, N + 1, 9), dtype=np.float64)
    rc = lib.nmpc_rollout_batch(
        ctypes.byref(spec),
        x0_c.ctypes.data_as(_DLP),
        U_c.ctypes.data_as(_DLP),
        X_c.ctypes.data_as(_DLP),
    )
    return X_c if rc == 0 else None


def total_cost_fast(solver, prob, X, U, lam, mu, lamT, muT):
    lib = _load_lib()
    if lib is None or X.shape[-1] != 9 or U.shape[-1] != 2:
        return None
    H, N = U.shape[:2]
    nc, ncT = lam.shape[-1], lamT.shape[-1]
    spec, keep = _build_spec(solver, prob, H, N, nc, ncT)
    if spec is None:
        return None
    X_c = np.ascontiguousarray(X, dtype=np.float64)
    U_c = np.ascontiguousarray(U, dtype=np.float64)
    lam_c = np.ascontiguousarray(lam, dtype=np.float64)
    mu_c = np.ascontiguousarray(mu, dtype=np.float64)
    lamT_c = np.ascontiguousarray(lamT, dtype=np.float64)
    muT_c = np.ascontiguousarray(muT, dtype=np.float64)
    J_out = np.empty(H, dtype=np.float64)
    base_out = np.empty(H, dtype=np.float64)
    viol_out = np.empty(H, dtype=np.float64)
    c_all = np.empty((H, N, nc), dtype=np.float64)
    cT_all = np.empty((H, ncT), dtype=np.float64)
    rc = lib.nmpc_total_cost_batch(
        ctypes.byref(spec),
        X_c.ctypes.data_as(_DLP),
        U_c.ctypes.data_as(_DLP),
        lam_c.ctypes.data_as(_DLP),
        mu_c.ctypes.data_as(_DLP),
        lamT_c.ctypes.data_as(_DLP),
        muT_c.ctypes.data_as(_DLP),
        J_out.ctypes.data_as(_DLP),
        base_out.ctypes.data_as(_DLP),
        viol_out.ctypes.data_as(_DLP),
        c_all.ctypes.data_as(_DLP),
        cT_all.ctypes.data_as(_DLP),
    )
    if rc != 0:
        return None
    return J_out, base_out, viol_out, c_all, cT_all


def solve_fast(solver, prob, x0, U, lam, mu, lamT, muT, reg, eps_fd):
    """Run C99 AL-iLQR if compiled library is available and prob provides _c_params()."""
    lib = _load_lib()
    if lib is None:
        return None
    H, N, _ = U.shape
    nc, ncT = lam.shape[-1], lamT.shape[-1]
    spec, keep = _build_spec(solver, prob, H, N, nc, ncT, eps_fd)
    if spec is None:
        return None

    x0_c = np.ascontiguousarray(np.broadcast_to(x0, (H, 9)), dtype=np.float64)
    U_c = np.ascontiguousarray(U, dtype=np.float64).copy()
    X_c = np.empty((H, N + 1, 9), dtype=np.float64)
    lam_c = np.ascontiguousarray(lam, dtype=np.float64).copy()
    mu_c = np.ascontiguousarray(mu, dtype=np.float64).copy()
    lamT_c = np.ascontiguousarray(lamT, dtype=np.float64).copy()
    muT_c = np.ascontiguousarray(muT, dtype=np.float64).copy()
    reg_c = np.ascontiguousarray(reg, dtype=np.float64).copy()
    J_out = np.empty(H, dtype=np.float64)
    base_out = np.empty(H, dtype=np.float64)
    viol_out = np.empty(H, dtype=np.float64)

    rc = lib.nmpc_solve_batch(
        ctypes.byref(spec),
        x0_c.ctypes.data_as(_DLP),
        U_c.ctypes.data_as(_DLP),
        X_c.ctypes.data_as(_DLP),
        lam_c.ctypes.data_as(_DLP),
        mu_c.ctypes.data_as(_DLP),
        lamT_c.ctypes.data_as(_DLP),
        muT_c.ctypes.data_as(_DLP),
        reg_c.ctypes.data_as(_DLP),
        J_out.ctypes.data_as(_DLP),
        base_out.ctypes.data_as(_DLP),
        viol_out.ctypes.data_as(_DLP),
    )
    if rc != 0:
        return None
    U[...] = U_c
    return {
        "X": X_c, "U": U_c,
        "lam": lam_c, "mu": mu_c,
        "lamT": lamT_c, "muT": muT_c,
        "cost": J_out, "base": base_out, "viol": viol_out, "reg": reg_c,
    }
