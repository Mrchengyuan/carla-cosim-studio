"""增广拉格朗日 iLQR（AL-iLQR，Gauss-Newton 形式），几个方案（拓扑类）一起批量求解。

问题（每个方案 h 各自独立）：
    min  ½ Σ_k ‖r(x_k, u_k, k)‖² + ½ ‖r_T(x_N)‖²
    s.t. x_{k+1} = f(x_k, u_k),   c(x_k, u_k, k) ≤ 0（k = 0..N−1），c_T(x_N) ≤ 0
不等式约束用增广拉格朗日（PHR）并入残差：每个约束一项 √μ · max(0, c + λ/μ)，
这样整个代价都是“残差平方和”，Hessian 用 Gauss-Newton 近似 JᵀJ（恒半正定，不用另加处理）。
雅可比用有限差分，所有方案、所有时刻、所有扰动方向一次批量算（numpy 向量化）。
实时迭代：每个控制周期只迭代 ITERS 次、更新一次乘子，热启动用上一周期的解（平移一个周期）。

problem 要提供：
    nx, nu, N, H
    dyn(x, u)            -> x_next                 形状 (..., nx), (..., nu)
    res(x, u, k, h)      -> (..., nr)  运行代价残差   k, h：与 x 同形状前缀的整数数组
    res_T(x, h)          -> (..., nrT) 终端代价残差
    con(x, u, k, h)      -> (..., nc)  运行约束（≤ 0 满足），已按量纲归一化
    con_T(x, h)          -> (..., ncT) 终端约束
"""
import numpy as np

try:
    import nmpc_fast
except Exception:
    nmpc_fast = None

EPS = 1e-5
ALPHAS = np.array([1.0, 0.5, 0.25, 0.1])


def _fd_jac(fun, x, u, eps=EPS):
    """fun(x, u) 对 (x, u) 的雅可比，有限差分：返回 f0 (..., m)，Jx (..., m, nx)，Ju (..., m, nu)。"""
    nx, nu = x.shape[-1], u.shape[-1]
    n = nx + nu
    pert = np.eye(n) * eps                                         # (n, n)
    xs = np.concatenate([x[..., None, :], x[..., None, :] + pert[None, :, :nx].reshape((1,) * (x.ndim - 1) + (n, nx))], axis=-2)
    us = np.concatenate([u[..., None, :], u[..., None, :] + pert[None, :, nx:].reshape((1,) * (u.ndim - 1) + (n, nu))], axis=-2)
    f = fun(xs, us)                                                # (..., n+1, m)
    f0 = f[..., 0, :]
    J = (f[..., 1:, :] - f0[..., None, :]) / eps                   # (..., n, m)
    J = np.swapaxes(J, -1, -2)                                     # (..., m, n)
    return f0, J[..., :nx], J[..., nx:]


def _fd_jac_x(fun, x, eps=EPS):
    """fun(x) 对 x 的雅可比（不含 u 扰动）：返回 f0 (..., m)，Jx (..., m, nx)。"""
    nx = x.shape[-1]
    pert = (np.eye(nx) * eps).reshape((1,) * (x.ndim - 1) + (nx, nx))
    xs = np.concatenate([x[..., None, :], x[..., None, :] + pert], axis=-2)
    f = fun(xs)
    f0 = f[..., 0, :]
    J = np.swapaxes((f[..., 1:, :] - f0[..., None, :]) / eps, -1, -2)
    return f0, J


def _inv_small(M):
    """Closed-form inverse for (H, 2, 2) matrices; falls back to np.linalg.inv for nu != 2."""
    if M.shape[-1] == 2:
        a, b, c, d = M[:, 0, 0], M[:, 0, 1], M[:, 1, 0], M[:, 1, 1]
        inv_det = 1.0 / (a * d - b * c)
        out = np.empty_like(M)
        out[:, 0, 0] = d * inv_det
        out[:, 0, 1] = -b * inv_det
        out[:, 1, 0] = -c * inv_det
        out[:, 1, 1] = a * inv_det
        return out
    return np.linalg.inv(M)


class ALiLQR:
    def __init__(self, problem, mu0=10.0, mu_max=1e4, mu_grow=4.0, iters=2, reg0=1e-4):
        self.p = problem
        self.mu0, self.mu_max, self.mu_grow = mu0, mu_max, mu_grow
        self.iters, self.reg0 = iters, reg0

    # ------------------------------------------------------------------ helpers
    def _idx(self, H, N):
        k = np.broadcast_to(np.arange(N)[None, :], (H, N))
        h = np.broadcast_to(np.arange(H)[:, None], (H, N))
        return k, h

    def _al_res(self, c, lam, mu):
        """PHR 增广拉格朗日项写成残差：√μ · max(0, c + λ/μ)。"""
        return np.sqrt(mu) * np.maximum(0.0, c + lam / mu)

    def rollout(self, x0, U):
        """x0 (H, nx)，U (H, N, nu) -> X (H, N+1, nx)。"""
        if nmpc_fast is not None:
            X = nmpc_fast.rollout_fast(self, self.p, x0, U)
            if X is not None:
                return X
        H, N = U.shape[:2]
        X = np.empty((H, N + 1, x0.shape[-1]))
        X[:, 0] = x0
        for k in range(N):
            X[:, k + 1] = self.p.dyn(X[:, k], U[:, k])
        return X

    def total_cost(self, X, U, lam, mu, lamT, muT):
        """每个方案的总代价（含增广拉格朗日项），以及不含约束项的“原始代价”和最大约束违反量。"""
        if nmpc_fast is not None:
            res = nmpc_fast.total_cost_fast(self, self.p, X, U, lam, mu, lamT, muT)
            if res is not None:
                return res
        p = self.p
        H, N = U.shape[:2]
        k, h = self._idx(H, N)
        r = p.res(X[:, :N], U, k, h)
        rT = p.res_T(X[:, N], np.arange(H))
        c = p.con(X[:, :N], U, k, h)
        cT = p.con_T(X[:, N], np.arange(H))
        base = 0.5 * (np.sum(r ** 2, axis=(1, 2)) + np.sum(rT ** 2, axis=1))
        al = 0.5 * (np.sum(self._al_res(c, lam, mu) ** 2 - lam ** 2 / mu, axis=(1, 2))
                    + np.sum(self._al_res(cT, lamT, muT) ** 2 - lamT ** 2 / muT, axis=1))
        viol = np.maximum(np.max(np.maximum(c[:, 1:], 0.0), axis=(1, 2)), np.max(np.maximum(cT, 0.0), axis=1))
        return base + al, base, viol, c, cT

    # ------------------------------------------------------------------ one solve
    def solve(self, x0, U, lam, mu, lamT, muT, reg=None):
        """从热启动 U 迭代 self.iters 次，再更新乘子。返回 dict（X, U, lam, mu, lamT, muT, cost, base, viol, reg）。"""
        p = self.p
        H, N, nu = U.shape
        nx = x0.shape[-1]
        reg = np.full(H, self.reg0) if reg is None else reg.copy()
        if nmpc_fast is not None and nx == 9 and nu == 2:
            fast = nmpc_fast.solve_fast(self, p, x0, U, lam, mu, lamT, muT, reg, EPS)
            if fast is not None:
                return fast

        x0 = np.broadcast_to(x0, (H, nx)).copy()
        X = self.rollout(x0, U)
        J, base, viol, c, cT = self.total_cost(X, U, lam, mu, lamT, muT)
        k_idx, h_idx = self._idx(H, N)
        hT = np.arange(H)
        eye_u = np.eye(nu)
        for _ in range(self.iters):
            # ---- 线性化（有限差分，全部批量；仅对起作用的约束算雅可比）
            Xk = X[:, :N]
            _, A, B = _fd_jac(p.dyn, Xk, U)                                         # (H,N,nx,nx), (H,N,nx,nu)
            kk = np.broadcast_to(k_idx[..., None], (H, N, nx + nu + 1))
            hh = np.broadcast_to(h_idx[..., None], (H, N, nx + nu + 1))
            r0, Rx, Ru = _fd_jac(lambda x, u: p.res(x, u, kk, hh), Xk, U)
            lx = np.einsum("hkri,hkr->hki", Rx, r0)
            lu = np.einsum("hkri,hkr->hki", Ru, r0)
            lxx = np.einsum("hkri,hkrj->hkij", Rx, Rx)
            luu = np.einsum("hkri,hkrj->hkij", Ru, Ru)
            lux = np.einsum("hkri,hkrj->hkij", Ru, Rx)

            act = (c + lam / mu) > 0.0                                              # 起作用的约束
            act_cols = np.flatnonzero(np.any(act, axis=(0, 1)))
            if len(act_cols):
                _, Cx, Cu = _fd_jac(lambda x, u: p.con(x, u, kk, hh)[..., act_cols], Xk, U)
                sm = np.sqrt(mu[..., act_cols]) * act[..., act_cols]
                ra = sm * (c[..., act_cols] + lam[..., act_cols] / mu[..., act_cols])
                Cx = Cx * sm[..., None]
                Cu = Cu * sm[..., None]
                lx = lx + np.einsum("hkri,hkr->hki", Cx, ra)
                lu = lu + np.einsum("hkri,hkr->hki", Cu, ra)
                lxx = lxx + np.einsum("hkri,hkrj->hkij", Cx, Cx)
                luu = luu + np.einsum("hkri,hkrj->hkij", Cu, Cu)
                lux = lux + np.einsum("hkri,hkrj->hkij", Cu, Cx)

            # 终端（仅对状态 x 扰动，跳过无效的 u 扰动与非活跃约束）
            xT = X[:, N]
            hT1 = np.broadcast_to(hT[:, None], (H, nx + 1))
            rT0, RTx = _fd_jac_x(lambda x: p.res_T(x, hT1), xT)
            Vx = np.einsum("hri,hr->hi", RTx, rT0)
            Vxx = np.einsum("hri,hrj->hij", RTx, RTx)
            actT = (cT + lamT / muT) > 0.0
            actT_cols = np.flatnonzero(np.any(actT, axis=0))
            if len(actT_cols):
                _, CTx = _fd_jac_x(lambda x: p.con_T(x, hT1)[..., actT_cols], xT)
                smT = np.sqrt(muT[:, actT_cols]) * actT[:, actT_cols]
                raT = smT * (cT[:, actT_cols] + lamT[:, actT_cols] / muT[:, actT_cols])
                CTx = CTx * smT[..., None]
                Vx = Vx + np.einsum("hri,hr->hi", CTx, raT)
                Vxx = Vxx + np.einsum("hri,hrj->hij", CTx, CTx)

            # ---- 反向递推（Riccati）
            Kfb = np.empty((H, N, nu, nx))
            kff = np.empty((H, N, nu))
            for k in range(N - 1, -1, -1):
                Ak, Bk = A[:, k], B[:, k]
                AkT = np.swapaxes(Ak, 1, 2)
                BkT = np.swapaxes(Bk, 1, 2)
                Qx = lx[:, k] + (AkT @ Vx[..., None])[..., 0]
                Qu = lu[:, k] + (BkT @ Vx[..., None])[..., 0]
                VA = Vxx @ Ak
                VB = Vxx @ Bk
                Qxx = lxx[:, k] + AkT @ VA
                Quu = luu[:, k] + BkT @ VB + reg[:, None, None] * eye_u
                Qux = lux[:, k] + BkT @ VA
                Qinv = _inv_small(Quu)
                K = -Qinv @ Qux
                kf = -(Qinv @ Qu[..., None])[..., 0]
                Kfb[:, k], kff[:, k] = K, kf
                # Quu @ K = -Qux, Quu @ kf = -Qu => exact simplification
                QuxT = np.swapaxes(Qux, 1, 2)
                Vx = Qx + (QuxT @ kf[..., None])[..., 0]
                Vxx = Qxx + QuxT @ K
                Vxx = 0.5 * (Vxx + np.swapaxes(Vxx, 1, 2))

            # ---- 前向（所有步长一起推演，复用 line-search 代价结果，避免重复算第 5 次 total_cost）
            nA = len(ALPHAS)
            Xn = np.empty((nA, H, N + 1, nx))
            Un = np.empty((nA, H, N, nu))
            Xn[:, :, 0] = x0
            al = ALPHAS[:, None, None]
            for k in range(N):
                dx = Xn[:, :, k] - X[None, :, k]
                Un[:, :, k] = U[None, :, k] + al * kff[None, :, k] + np.einsum("hij,ahj->ahi", Kfb[:, k], dx)
                Xn[:, :, k + 1] = p.dyn(Xn[:, :, k], Un[:, :, k])
            results = [self.total_cost(Xn[a], Un[a], lam, mu, lamT, muT) for a in range(nA)]
            costs = np.array([r[0] for r in results])
            best = np.argmin(costs, axis=0)
            improved = costs[best, hT] < J
            for h in range(H):
                if improved[h]:
                    ba = int(best[h])
                    r_best = results[ba]
                    X[h], U[h] = Xn[ba, h], Un[ba, h]
                    J[h], base[h], viol[h] = r_best[0][h], r_best[1][h], r_best[2][h]
                    c[h], cT[h] = r_best[3][h], r_best[4][h]
                    reg[h] = max(self.reg0, reg[h] / 3.0)
                else:
                    reg[h] = min(1e3, reg[h] * 10.0)
        # ---- 乘子更新（PHR）；没满足的约束加大罚因子
        lam = np.maximum(0.0, lam + mu * c)
        lamT = np.maximum(0.0, lamT + muT * cT)
        mu = np.where(c > 1e-3, np.minimum(mu * self.mu_grow, self.mu_max), mu)
        muT = np.where(cT > 1e-3, np.minimum(muT * self.mu_grow, self.mu_max), muT)
        return {"X": X, "U": U, "lam": lam, "mu": mu, "lamT": lamT, "muT": muT,
                "cost": J, "base": base, "viol": viol, "reg": reg}
