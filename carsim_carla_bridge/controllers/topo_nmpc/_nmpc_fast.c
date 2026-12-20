/*
 * Fast C99 AL-iLQR solver kernel for controllers/topo_nmpc/_Problem.
 * Mathematically equivalent to nmpc_solver.ALiLQR.solve() with exact
 * active-constraint & active-obstacle pruning, closed-form 2x2 Riccati
 * inverse, and stack-allocated L1-resident matrices.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NX 9
#define NU 2
#define NR 8
#define NRT 4
#define NALPHAS 4

enum { S_I = 0, EY_I = 1, EPSI_I = 2, VX_I = 3, VY_I = 4, R_I = 5, DELTA_I = 6, AX_I = 7, DC_I = 8 };

typedef struct {
    /* Vehicle parameters */
    double m, I, a, b, L;
    double By, Cy, Ey, D_ratio, front_scale, rear_scale, tau_delta, tau_ax, g;
    double Df_eff, Dr_eff;
    /* Problem constants & weights */
    double dt_mpc, eps_fd, clear_smooth;
    double ax_max, ax_min, delta_max, delta_rate_max;
    double g_lim, half_w, front, rear, lane_margin, stop_margin, stop_s;
    int has_stop;
    double w_epsi, w_v, w_ay, w_ax, w_jerk, w_drate, w_delta;
    double w_ey_t, w_epsi_t, w_v_t;
    double mu_max, mu_grow, reg0;
    /* Dimensions */
    int H, N, M, n_obs, n_circles, nc, ncT, iters, nominal;
    /* Grid pointers */
    const double *path_s, *path_kap;
    int path_n;
    double path_s0, path_inv_ds;
    int path_uniform;
    const double *vref_s, *vref_v;
    int vref_n;
    double vref_s0, vref_inv_ds;
    int vref_uniform;
    /* Per-hypothesis / per-step problem arrays */
    const double *targets;  /* (H,) */
    const double *vscale;   /* (H,) */
    const double *w_ey;     /* (H, N) */
    const double *left_b;   /* (H, N+1) */
    const double *right_b;  /* (H, N+1) */
    const double *circ;     /* (n_circles,) */
    /* Obstacle arrays: (N+1, M) and (M,) */
    const double *os, *od;
    const double *oA, *oB, *ahead, *ohd, *clearance, *ohs, *olat, *gfix, *gtime;
} NmpcSpec;

static inline double clampd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline double interp1d(double x, const double *xs, const double *ys, int n,
                              int uniform, double x0, double inv_dx) {
    if (n <= 1) return ys[0];
    if (uniform) {
        double u = (x - x0) * inv_dx;
        if (u <= 0.0) return ys[0];
        if (u >= (double)(n - 1)) return ys[n - 1];
        int i = (int)u;
        double f = u - (double)i;
        return ys[i] + f * (ys[i + 1] - ys[i]);
    }
    if (x <= xs[0]) return ys[0];
    if (x >= xs[n - 1]) return ys[n - 1];
    int lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        int mid = (lo + hi) >> 1;
        if (xs[mid] <= x) lo = mid;
        else hi = mid;
    }
    double denom = xs[hi] - xs[lo];
    double f = denom > 0.0 ? (x - xs[lo]) / denom : 0.0;
    return ys[lo] + f * (ys[hi] - ys[lo]);
}

static inline double get_kap(const NmpcSpec *p, double s) {
    return interp1d(s, p->path_s, p->path_kap, p->path_n, p->path_uniform, p->path_s0, p->path_inv_ds);
}

static inline double get_vref(const NmpcSpec *p, double s) {
    return interp1d(s, p->vref_s, p->vref_v, p->vref_n, p->vref_uniform, p->vref_s0, p->vref_inv_ds);
}

static inline double pacejka(const NmpcSpec *p, double alpha) {
    double Ba = p->By * alpha;
    return sin(p->Cy * atan(Ba - p->Ey * (Ba - atan(Ba))));
}

static void deriv(const NmpcSpec *p, const double x[NX], const double u[NU], double dx[NX]) {
    const double s = x[S_I], ey = x[EY_I], ep = x[EPSI_I];
    const double vx = x[VX_I], vy = x[VY_I], r = x[R_I];
    const double de = x[DELTA_I], ax = x[AX_I], dc = x[DC_I];

    const double vxe = vx > 1.0 ? vx : 1.0;
    const double af = de - atan2(vy + p->a * r, vxe);
    const double ar = -atan2(vy - p->b * r, vxe);
    const double Fyf = p->Df_eff * pacejka(p, af);
    const double Fyr = p->Dr_eff * pacejka(p, ar);
    const double cd = cos(de), sd = sin(de);

    double vx_dot = ax + r * vy - Fyf * sd / p->m;
    if (vx_dot < 0.0 && vx < 0.5) {
        vx_dot *= clampd(vx / 0.5, 0.0, 1.0);
    }
    double vy_dyn = (Fyf * cd + Fyr) / p->m - r * vx;
    double r_dyn = (p->a * Fyf * cd - p->b * Fyr) / p->I;

    double vy_dot, r_dot;
    if (vx < 6.0) {
        double tan_de = sd / cd;
        double tan_b = (p->b / p->L) * tan_de;
        double cos_b = 1.0 / sqrt(1.0 + tan_b * tan_b);
        double vabs = vx > 0.0 ? vx : 0.0;
        double r_k = vabs * cos_b * tan_de / p->L;
        double vy_k = vabs * tan_b;
        double w = clampd((vx - 3.0) / 3.0, 0.0, 1.0);
        vy_dot = w * vy_dyn + (1.0 - w) * (vy_k - vy) / 0.08;
        r_dot = w * r_dyn + (1.0 - w) * (r_k - r) / 0.08;
    } else {
        vy_dot = vy_dyn;
        r_dot = r_dyn;
    }

    const double kap = get_kap(p, s);
    const double ce = cos(ep), se = sin(ep);
    double denom = 1.0 - kap * ey;
    if (denom < 0.2) denom = 0.2;
    const double s_dot = (vx * ce - vy * se) / denom;
    const double ey_dot = vx * se + vy * ce;
    const double ep_dot = r - kap * s_dot;

    dx[0] = s_dot;
    dx[1] = ey_dot;
    dx[2] = ep_dot;
    dx[3] = vx_dot;
    dx[4] = vy_dot;
    dx[5] = r_dot;
    dx[6] = (dc - de) / p->tau_delta;
    dx[7] = (u[0] - ax) / p->tau_ax;
    dx[8] = u[1];
}

static void dyn_step(const NmpcSpec *p, const double x[NX], const double u[NU], double xn[NX]) {
    double k1[NX], xm[NX], k2[NX];
    const double dt = p->dt_mpc;
    const double hdt = 0.5 * dt;
    deriv(p, x, u, k1);
    for (int i = 0; i < NX; ++i) xm[i] = x[i] + hdt * k1[i];
    deriv(p, xm, u, k2);
    for (int i = 0; i < NX; ++i) xn[i] = x[i] + dt * k2[i];
}

static void eval_res(const NmpcSpec *p, const double x[NX], const double u[NU], int h, int k, double r[NR]) {
    const double kap = get_kap(p, x[S_I]);
    const double vs = p->nominal ? 1.0 : p->vscale[h];
    const double vref = get_vref(p, x[S_I]) * vs;
    const double ay = x[VX_I] * x[R_I] - x[VX_I] * x[VX_I] * kap;
    r[0] = p->w_ey[h * p->N + k] * (x[EY_I] - p->targets[h]);
    r[1] = p->w_epsi * x[EPSI_I];
    r[2] = p->w_v * (x[VX_I] - vref);
    r[3] = p->w_ay * ay;
    r[4] = p->w_ax * u[0];
    r[5] = p->w_jerk * (u[0] - x[AX_I]) / p->tau_ax;
    r[6] = p->w_drate * u[1];
    r[7] = p->w_delta * x[DC_I];
}

static void eval_res_T(const NmpcSpec *p, const double x[NX], int h, double rT[NRT]) {
    const double vs = p->nominal ? 1.0 : p->vscale[h];
    const double vref = get_vref(p, x[S_I]) * vs;
    rT[0] = p->w_ey_t * (x[EY_I] - p->targets[h]);
    rT[1] = p->w_epsi_t * x[EPSI_I];
    rT[2] = p->w_v_t * (x[VX_I] - vref);
    rT[3] = p->w_epsi_t * 0.5 * x[R_I];
}

/* Evaluate a single state constraint (idx in 0..ncT-1) at (x, h, k). */
static double eval_state_con_one(const NmpcSpec *p, const double x[NX], int h, int k, int idx) {
    const int M = p->M;
    const int NC = p->n_circles;
    if (idx < 4) {
        if (idx == 0) {
            double axg = x[AX_I] / p->g_lim;
            double ayg = (x[VX_I] * x[R_I]) / p->g_lim;
            return axg * axg + ayg * ayg - 1.0;
        }
        if (idx == 1) {
            return x[EY_I] + p->half_w - (p->left_b[h * (p->N + 1) + k] - p->lane_margin);
        }
        if (idx == 2) {
            return (p->right_b[h * (p->N + 1) + k] + p->lane_margin) - (x[EY_I] - p->half_w);
        }
        return -x[VX_I] / 5.0;
    }
    const int stop_idx = 4 + (NC + 2) * M;
    if (idx == stop_idx) {
        return (x[S_I] + p->front - (p->stop_s - p->stop_margin)) / 2.0;
    }
    const int rel = idx - 4;
    const int blk = rel / M;
    const int j = rel - blk * M;
    const double osk = p->os[k * M + j];
    const double odk = p->od[k * M + j];
    if (blk < NC) {
        double ce = cos(x[EPSI_I]), se = sin(x[EPSI_I]);
        double l = p->circ[blk];
        double ds = (x[S_I] + l * ce - osk) / p->oA[j];
        double dd = (x[EY_I] + l * se - odk) / p->oB[j];
        return 1.0 - ds * ds - dd * dd;
    }
    if (blk == NC) {
        if (p->clearance[j] <= 0.0) return -1.0;
        double eps = p->clear_smooth;
        double ce = fabs(cos(x[EPSI_I])), se = fabs(sin(x[EPSI_I]));
        double hs = p->front * ce + p->half_w * se;
        double hd = p->front * se + p->half_w * ce;
        double ds = x[S_I] - osk;
        double dd = x[EY_I] - odk;
        double sep_s = sqrt(ds * ds + eps * eps) - eps - hs - p->ohs[j];
        double sep_d = sqrt(dd * dd + eps * eps) - eps - hd - p->ohd[j];
        double diff = sep_s - sep_d;
        double gap_lower = 0.5 * (sep_s + sep_d + sqrt(diff * diff + eps * eps) - eps);
        return p->clearance[j] - gap_lower;
    }
    /* blk == NC + 1: longitudinal following / rear gap */
    double dey = x[EY_I] - odk;
    double dd = sqrt(dey * dey + 0.01);
    double z = clampd((dd - p->olat[j]) / 0.1, -50.0, 50.0);
    double w = 1.0 / (1.0 + exp(z));
    double c_long;
    if (p->ahead[j] > 0.5) {
        double vpos = x[VX_I] > 0.0 ? x[VX_I] : 0.0;
        double need_f = p->gfix[j] + p->gtime[j] * vpos;
        c_long = (x[S_I] + p->front + need_f) - (osk - p->ohs[j]);
    } else {
        c_long = (osk + p->ohs[j] + p->gfix[j]) - (x[S_I] - p->rear);
    }
    return (c_long / 10.0) * w;
}

/* Fill all state constraints c_out[0..ncT-1] for (h, k). Only evaluates active obstacles j < n_obs
 * (and checks dummy slots j >= n_obs only when lam_st != NULL && lam_st[idx] > 0). */
static void eval_state_con_all(const NmpcSpec *p, const double x[NX], int h, int k,
                               const double *lam_st, double *c_out) {
    const int M = p->M;
    const int n_obs = p->n_obs;
    const int NC = p->n_circles;
    const double s = x[S_I], ey = x[EY_I], ep = x[EPSI_I], vx = x[VX_I], r = x[R_I], ax = x[AX_I];

    double axg = ax / p->g_lim;
    double ayg = (vx * r) / p->g_lim;
    c_out[0] = axg * axg + ayg * ayg - 1.0;
    c_out[1] = ey + p->half_w - (p->left_b[h * (p->N + 1) + k] - p->lane_margin);
    c_out[2] = (p->right_b[h * (p->N + 1) + k] + p->lane_margin) - (ey - p->half_w);
    c_out[3] = -vx / 5.0;

    const double ce = cos(ep), se = sin(ep);
    const double ace = fabs(ce), ase = fabs(se);
    const double half_s = p->front * ace + p->half_w * ase;
    const double half_d = p->front * ase + p->half_w * ace;
    const double eps = p->clear_smooth;
    const double eps2 = eps * eps;
    const double vpos = vx > 0.0 ? vx : 0.0;

    const double *osk = p->os + k * M;
    const double *odk = p->od + k * M;

    /* Circle positions */
    double sc[8], dc[8];
    for (int ci = 0; ci < NC; ++ci) {
        sc[ci] = s + p->circ[ci] * ce;
        dc[ci] = ey + p->circ[ci] * se;
    }

    for (int ci = 0; ci < NC; ++ci) {
        double *row = c_out + 4 + ci * M;
        for (int j = 0; j < n_obs; ++j) {
            double ds = (sc[ci] - osk[j]) / p->oA[j];
            double dd = (dc[ci] - odk[j]) / p->oB[j];
            row[j] = 1.0 - ds * ds - dd * dd;
        }
        for (int j = n_obs; j < M; ++j) {
            row[j] = -1e8;
        }
    }

    double *clr_row = c_out + 4 + NC * M;
    double *fol_row = c_out + 4 + (NC + 1) * M;
    for (int j = 0; j < n_obs; ++j) {
        if (p->clearance[j] > 0.0) {
            double ds = s - osk[j];
            double dd = ey - odk[j];
            double sep_s = sqrt(ds * ds + eps2) - eps - half_s - p->ohs[j];
            double sep_d = sqrt(dd * dd + eps2) - eps - half_d - p->ohd[j];
            double diff = sep_s - sep_d;
            double gap_lower = 0.5 * (sep_s + sep_d + sqrt(diff * diff + eps2) - eps);
            clr_row[j] = p->clearance[j] - gap_lower;
        } else {
            clr_row[j] = -1.0;
        }
        double dey = ey - odk[j];
        double dd_f = sqrt(dey * dey + 0.01);
        double z = clampd((dd_f - p->olat[j]) / 0.1, -50.0, 50.0);
        double w = 1.0 / (1.0 + exp(z));
        double c_long = (p->ahead[j] > 0.5)
                            ? ((s + p->front + p->gfix[j] + p->gtime[j] * vpos) - (osk[j] - p->ohs[j]))
                            : ((osk[j] + p->ohs[j] + p->gfix[j]) - (s - p->rear));
        fol_row[j] = (c_long / 10.0) * w;
    }
    for (int j = n_obs; j < M; ++j) {
        clr_row[j] = -1.0;
        if (lam_st && lam_st[4 + (NC + 1) * M + j] > 0.0) {
            double dd_f = sqrt(ey * ey + 0.01);
            double z = clampd((dd_f - 1.0) / 0.1, -50.0, 50.0);
            double w = 1.0 / (1.0 + exp(z));
            fol_row[j] = ((s + p->front - 1e4) / 10.0) * w;
        } else {
            fol_row[j] = -1.0;
        }
    }
    if (p->has_stop) {
        c_out[4 + (NC + 2) * M] = (s + p->front - (p->stop_s - p->stop_margin)) / 2.0;
    }
}

static inline void eval_input_con(const NmpcSpec *p, const double x[NX], const double u[NU], double c_in[6]) {
    c_in[0] = (u[0] - p->ax_max) / 2.0;
    c_in[1] = (p->ax_min - u[0]) / 2.0;
    c_in[2] = (x[DC_I] - p->delta_max) / 0.1;
    c_in[3] = (-p->delta_max - x[DC_I]) / 0.1;
    c_in[4] = (u[1] - p->delta_rate_max) / 0.2;
    c_in[5] = (-p->delta_rate_max - u[1]) / 0.2;
}

/* Evaluate total cost (base + al), base, viol, and optionally write c / cT for hypothesis h. */
static void eval_traj_cost(const NmpcSpec *p, int h,
                           const double *Xh, const double *Uh,
                           const double *lam_h, const double *mu_h,
                           const double *lamT_h, const double *muT_h,
                           double *out_J, double *out_base, double *out_viol,
                           double *c_out, double *cT_out) {
    const int N = p->N, nc = p->nc, ncT = p->ncT;
    double base = 0.0, al = 0.0, viol = 0.0;
    double r[NR], c_buf[256];

    for (int k = 0; k < N; ++k) {
        const double *xk = Xh + k * NX;
        const double *uk = Uh + k * NU;
        const double *lk = lam_h + k * nc;
        const double *mk = mu_h + k * nc;
        double *ck = c_out ? (c_out + k * nc) : c_buf;

        eval_res(p, xk, uk, h, k, r);
        for (int i = 0; i < NR; ++i) base += r[i] * r[i];

        eval_input_con(p, xk, uk, ck);
        eval_state_con_all(p, xk, h, k, lk + 6, ck + 6);

        for (int i = 0; i < nc; ++i) {
            double ci = ck[i];
            double li = lk[i], mi = mk[i];
            double v = ci + li / mi;
            double al_sq = v > 0.0 ? (mi * v * v) : 0.0;
            al += al_sq - (li * li) / mi;
            if (k >= 1 && ci > viol) viol = ci;
        }
    }

    const double *xN = Xh + N * NX;
    double rT[NRT];
    eval_res_T(p, xN, h, rT);
    for (int i = 0; i < NRT; ++i) base += rT[i] * rT[i];

    double *cTk = cT_out ? cT_out : c_buf;
    eval_state_con_all(p, xN, h, N, lamT_h, cTk);
    for (int i = 0; i < ncT; ++i) {
        double ci = cTk[i];
        double li = lamT_h[i], mi = muT_h[i];
        double v = ci + li / mi;
        double al_sq = v > 0.0 ? (mi * v * v) : 0.0;
        al += al_sq - (li * li) / mi;
        if (ci > viol) viol = ci;
    }

    base *= 0.5;
    al *= 0.5;
    *out_base = base;
    *out_J = base + al;
    *out_viol = viol;
}

/* Accumulate gradient & Gauss-Newton Hessian of one active state constraint idx at (x, h, k). */
static void accum_state_con_gn(const NmpcSpec *p, const double x[NX], int h, int k,
                               int idx, double c0, double sm, double ra,
                               double lx[NX], double lxx[NX][NX]) {
    const double eps = p->eps_fd;
    const double inv_eps = 1.0 / eps;
    /* Determine which state indices this constraint actually depends on */
    int vars[4], nv = 0;
    if (idx == 0) {
        vars[0] = VX_I; vars[1] = R_I; vars[2] = AX_I; nv = 3;
    } else if (idx == 1 || idx == 2) {
        vars[0] = EY_I; nv = 1;
    } else if (idx == 3) {
        vars[0] = VX_I; nv = 1;
    } else if (idx == 4 + (p->n_circles + 2) * p->M) {
        vars[0] = S_I; nv = 1;
    } else {
        int blk = (idx - 4) / p->M;
        if (blk <= p->n_circles) {
            vars[0] = S_I; vars[1] = EY_I; vars[2] = EPSI_I; nv = 3;
        } else {
            vars[0] = S_I; vars[1] = EY_I; vars[2] = VX_I; nv = 3;
        }
    }

    double g[4];
    double xp[NX];
    memcpy(xp, x, sizeof(xp));
    for (int vi = 0; vi < nv; ++vi) {
        int d = vars[vi];
        xp[d] = x[d] + eps;
        double cp = eval_state_con_one(p, xp, h, k, idx);
        xp[d] = x[d];
        g[vi] = ((cp - c0) * inv_eps) * sm;
    }
    for (int a = 0; a < nv; ++a) {
        int ia = vars[a];
        double ga = g[a];
        lx[ia] += ga * ra;
        for (int b = 0; b < nv; ++b) {
            lxx[ia][vars[b]] += ga * g[b];
        }
    }
}

/*
 * Solve AL-iLQR for all H hypotheses in place.
 * Arrays (contiguous C float64):
 *   x0: (H, NX), U: (H, N, NU) in/out, X: (H, N+1, NX) out,
 *   lam, mu: (H, N, nc) in/out, lamT, muT: (H, ncT) in/out,
 *   reg: (H,) in/out, J_out, base_out, viol_out: (H,) out.
 */
int nmpc_solve_batch(const NmpcSpec *p,
                     const double *x0_all,
                     double *U_all,
                     double *X_all,
                     double *lam_all,
                     double *mu_all,
                     double *lamT_all,
                     double *muT_all,
                     double *reg_all,
                     double *J_out,
                     double *base_out,
                     double *viol_out) {
    static const double ALPHAS[NALPHAS] = {1.0, 0.5, 0.25, 0.1};
    const int H = p->H, N = p->N, nc = p->nc, ncT = p->ncT;
    const double eps = p->eps_fd, inv_eps = 1.0 / eps;

    if (nc > 256 || N > 128) return -1;

    /* Per-hypothesis workspace (fits comfortably in L1/L2 cache) */
    double A[128][NX][NX];
    double B[128][NX][NU];
    double lx[128][NX];
    double lu[128][NU];
    double lxx[128][NX][NX];
    double luu[128][NU][NU];
    double lux[128][NU][NX];
    double Kfb[128][NU][NX];
    double kff[128][NU];

    double *c_cur = (double *)malloc((size_t)N * (size_t)nc * sizeof(double));
    double *cT_cur = (double *)malloc((size_t)ncT * sizeof(double));
    double *c_cand = (double *)malloc((size_t)N * (size_t)nc * sizeof(double));
    double *cT_cand = (double *)malloc((size_t)ncT * sizeof(double));
    double *X_cand = (double *)malloc((size_t)(N + 1) * NX * sizeof(double));
    double *U_cand = (double *)malloc((size_t)N * NU * sizeof(double));
    double *X_best = (double *)malloc((size_t)(N + 1) * NX * sizeof(double));
    double *U_best = (double *)malloc((size_t)N * NU * sizeof(double));
    double *c_best = (double *)malloc((size_t)N * (size_t)nc * sizeof(double));
    double *cT_best = (double *)malloc((size_t)ncT * sizeof(double));

    if (!c_cur || !cT_cur || !c_cand || !cT_cand || !X_cand || !U_cand || !X_best || !U_best || !c_best || !cT_best) {
        free(c_cur); free(cT_cur); free(c_cand); free(cT_cand);
        free(X_cand); free(U_cand); free(X_best); free(U_best); free(c_best); free(cT_best);
        return -2;
    }

    for (int h = 0; h < H; ++h) {
        const double *x0 = x0_all + h * NX;
        double *Uh = U_all + h * N * NU;
        double *Xh = X_all + h * (N + 1) * NX;
        double *lam_h = lam_all + h * N * nc;
        double *mu_h = mu_all + h * N * nc;
        double *lamT_h = lamT_all + h * ncT;
        double *muT_h = muT_all + h * ncT;
        double reg = reg_all[h];

        /* Initial rollout */
        memcpy(Xh, x0, NX * sizeof(double));
        for (int k = 0; k < N; ++k) {
            dyn_step(p, Xh + k * NX, Uh + k * NU, Xh + (k + 1) * NX);
        }
        double J, base, viol;
        eval_traj_cost(p, h, Xh, Uh, lam_h, mu_h, lamT_h, muT_h, &J, &base, &viol, c_cur, cT_cur);

        for (int it = 0; it < p->iters; ++it) {
            /* ---- Linearize along (Xh, Uh) ---- */
            for (int k = 0; k < N; ++k) {
                const double *xk = Xh + k * NX;
                const double *uk = Uh + k * NU;
                const double *lk = lam_h + k * nc;
                const double *mk = mu_h + k * nc;
                const double *ck = c_cur + k * nc;

                /* Dynamics FD: A[k] (NX x NX), B[k] (NX x NU) */
                double f0[NX], fp[NX], xp[NX], up[NU];
                const double *xnext = Xh + (k + 1) * NX;
                memcpy(f0, xnext, sizeof(f0));
                memcpy(xp, xk, sizeof(xp));
                memcpy(up, uk, sizeof(up));
                for (int j = 0; j < NX; ++j) {
                    xp[j] = xk[j] + eps;
                    dyn_step(p, xp, uk, fp);
                    xp[j] = xk[j];
                    for (int i = 0; i < NX; ++i) A[k][i][j] = (fp[i] - f0[i]) * inv_eps;
                }
                for (int j = 0; j < NU; ++j) {
                    up[j] = uk[j] + eps;
                    dyn_step(p, xk, up, fp);
                    up[j] = uk[j];
                    for (int i = 0; i < NX; ++i) B[k][i][j] = (fp[i] - f0[i]) * inv_eps;
                }

                /* Residual FD (only on the variables that res actually touches!) */
                double r0[NR], rp[NR];
                eval_res(p, xk, uk, h, k, r0);
                double Rx[NR][NX], Ru[NR][NU];
                memset(Rx, 0, sizeof(Rx));
                memset(Ru, 0, sizeof(Ru));
                /* res touches S, EY, EPSI, VX, R, AX, DC (not VY or DELTA) */
                static const int res_xvars[7] = {S_I, EY_I, EPSI_I, VX_I, R_I, AX_I, DC_I};
                for (int vi = 0; vi < 7; ++vi) {
                    int j = res_xvars[vi];
                    xp[j] = xk[j] + eps;
                    eval_res(p, xp, uk, h, k, rp);
                    xp[j] = xk[j];
                    for (int i = 0; i < NR; ++i) Rx[i][j] = (rp[i] - r0[i]) * inv_eps;
                }
                /* Ru is exact constant */
                Ru[4][0] = p->w_ax;
                Ru[5][0] = p->w_jerk / p->tau_ax;
                Ru[6][1] = p->w_drate;

                /* Gauss-Newton from residuals */
                double *lxk = lx[k], *luk = lu[k];
                memset(lxk, 0, NX * sizeof(double));
                memset(luk, 0, NU * sizeof(double));
                memset(lxx[k], 0, sizeof(lxx[k]));
                memset(luu[k], 0, sizeof(luu[k]));
                memset(lux[k], 0, sizeof(lux[k]));

                for (int r_i = 0; r_i < NR; ++r_i) {
                    double rv = r0[r_i];
                    for (int i = 0; i < NX; ++i) {
                        double rx_i = Rx[r_i][i];
                        if (rx_i == 0.0) continue;
                        lxk[i] += rx_i * rv;
                        for (int j = 0; j < NX; ++j) {
                            lxx[k][i][j] += rx_i * Rx[r_i][j];
                        }
                    }
                    for (int i = 0; i < NU; ++i) {
                        double ru_i = Ru[r_i][i];
                        if (ru_i == 0.0) continue;
                        luk[i] += ru_i * rv;
                        for (int j = 0; j < NU; ++j) {
                            luu[k][i][j] += ru_i * Ru[r_i][j];
                        }
                        for (int j = 0; j < NX; ++j) {
                            lux[k][i][j] += ru_i * Rx[r_i][j];
                        }
                    }
                }

                /* Active input/dc constraints 0..5 (exact constant derivatives!) */
                for (int ci = 0; ci < 6; ++ci) {
                    double v = ck[ci] + lk[ci] / mk[ci];
                    if (v <= 0.0) continue;
                    double sm = sqrt(mk[ci]);
                    double ra = sm * v;
                    if (ci == 0) {
                        double g = 0.5 * sm;
                        luk[0] += g * ra;
                        luu[k][0][0] += g * g;
                    } else if (ci == 1) {
                        double g = -0.5 * sm;
                        luk[0] += g * ra;
                        luu[k][0][0] += g * g;
                    } else if (ci == 2) {
                        double g = 10.0 * sm;
                        lxk[DC_I] += g * ra;
                        lxx[k][DC_I][DC_I] += g * g;
                    } else if (ci == 3) {
                        double g = -10.0 * sm;
                        lxk[DC_I] += g * ra;
                        lxx[k][DC_I][DC_I] += g * g;
                    } else if (ci == 4) {
                        double g = 5.0 * sm;
                        luk[1] += g * ra;
                        luu[k][1][1] += g * g;
                    } else {
                        double g = -5.0 * sm;
                        luk[1] += g * ra;
                        luu[k][1][1] += g * g;
                    }
                }

                /* Active state constraints 6..nc-1 */
                for (int ci = 0; ci < ncT; ++ci) {
                    double c0 = ck[6 + ci];
                    double v = c0 + lk[6 + ci] / mk[6 + ci];
                    if (v <= 0.0) continue;
                    double sm = sqrt(mk[6 + ci]);
                    double ra = sm * v;
                    accum_state_con_gn(p, xk, h, k, ci, c0, sm, ra, lxk, lxx[k]);
                }
            }

            /* ---- Terminal cost & active terminal constraints ---- */
            const double *xN = Xh + N * NX;
            double rT0[NRT], rTp[NRT], xpN[NX];
            eval_res_T(p, xN, h, rT0);
            double RTx[NRT][NX];
            memset(RTx, 0, sizeof(RTx));
            memcpy(xpN, xN, sizeof(xpN));
            /* res_T touches S, EY, EPSI, VX, R */
            static const int resT_xvars[5] = {S_I, EY_I, EPSI_I, VX_I, R_I};
            for (int vi = 0; vi < 5; ++vi) {
                int j = resT_xvars[vi];
                xpN[j] = xN[j] + eps;
                eval_res_T(p, xpN, h, rTp);
                xpN[j] = xN[j];
                for (int i = 0; i < NRT; ++i) RTx[i][j] = (rTp[i] - rT0[i]) * inv_eps;
            }
            double Vx[NX], Vxx[NX][NX];
            memset(Vx, 0, sizeof(Vx));
            memset(Vxx, 0, sizeof(Vxx));
            for (int r_i = 0; r_i < NRT; ++r_i) {
                double rv = rT0[r_i];
                for (int i = 0; i < NX; ++i) {
                    double rx_i = RTx[r_i][i];
                    if (rx_i == 0.0) continue;
                    Vx[i] += rx_i * rv;
                    for (int j = 0; j < NX; ++j) Vxx[i][j] += rx_i * RTx[r_i][j];
                }
            }
            for (int ci = 0; ci < ncT; ++ci) {
                double c0 = cT_cur[ci];
                double v = c0 + lamT_h[ci] / muT_h[ci];
                if (v <= 0.0) continue;
                double sm = sqrt(muT_h[ci]);
                double ra = sm * v;
                accum_state_con_gn(p, xN, h, N, ci, c0, sm, ra, Vx, Vxx);
            }

            /* ---- Backward Riccati pass ---- */
            for (int k = N - 1; k >= 0; --k) {
                double Qx[NX], Qu[NU];
                double VA[NX][NX], VB[NX][NU];
                double Qxx[NX][NX], Quu[NU][NU], Qux[NU][NX];

                for (int i = 0; i < NX; ++i) {
                    double s = lx[k][i];
                    for (int j = 0; j < NX; ++j) s += A[k][j][i] * Vx[j];
                    Qx[i] = s;
                }
                for (int i = 0; i < NU; ++i) {
                    double s = lu[k][i];
                    for (int j = 0; j < NX; ++j) s += B[k][j][i] * Vx[j];
                    Qu[i] = s;
                }
                for (int i = 0; i < NX; ++i) {
                    for (int j = 0; j < NX; ++j) {
                        double s = 0.0;
                        for (int m = 0; m < NX; ++m) s += Vxx[i][m] * A[k][m][j];
                        VA[i][j] = s;
                    }
                    for (int j = 0; j < NU; ++j) {
                        double s = 0.0;
                        for (int m = 0; m < NX; ++m) s += Vxx[i][m] * B[k][m][j];
                        VB[i][j] = s;
                    }
                }
                for (int i = 0; i < NX; ++i) {
                    for (int j = 0; j < NX; ++j) {
                        double s = lxx[k][i][j];
                        for (int m = 0; m < NX; ++m) s += A[k][m][i] * VA[m][j];
                        Qxx[i][j] = s;
                    }
                }
                for (int i = 0; i < NU; ++i) {
                    for (int j = 0; j < NU; ++j) {
                        double s = luu[k][i][j] + (i == j ? reg : 0.0);
                        for (int m = 0; m < NX; ++m) s += B[k][m][i] * VB[m][j];
                        Quu[i][j] = s;
                    }
                    for (int j = 0; j < NX; ++j) {
                        double s = lux[k][i][j];
                        for (int m = 0; m < NX; ++m) s += B[k][m][i] * VA[m][j];
                        Qux[i][j] = s;
                    }
                }

                /* Closed-form 2x2 inverse of Quu */
                double q00 = Quu[0][0], q01 = Quu[0][1], q10 = Quu[1][0], q11 = Quu[1][1];
                double det = q00 * q11 - q01 * q10;
                double inv_det = 1.0 / det;
                double qi00 = q11 * inv_det, qi01 = -q01 * inv_det;
                double qi10 = -q10 * inv_det, qi11 = q00 * inv_det;

                double kf0 = -(qi00 * Qu[0] + qi01 * Qu[1]);
                double kf1 = -(qi10 * Qu[0] + qi11 * Qu[1]);
                kff[k][0] = kf0;
                kff[k][1] = kf1;

                for (int j = 0; j < NX; ++j) {
                    Kfb[k][0][j] = -(qi00 * Qux[0][j] + qi01 * Qux[1][j]);
                    Kfb[k][1][j] = -(qi10 * Qux[0][j] + qi11 * Qux[1][j]);
                }

                /* Exact algebraic identity: Quu*kf = -Qu, Quu*K = -Qux =>
                 * Vx = Qx + Qux^T * kf, Vxx = sym(Qxx + Qux^T * K) */
                for (int i = 0; i < NX; ++i) {
                    Vx[i] = Qx[i] + Qux[0][i] * kf0 + Qux[1][i] * kf1;
                }
                for (int i = 0; i < NX; ++i) {
                    for (int j = i; j < NX; ++j) {
                        double v_ij = Qxx[i][j] + Qux[0][i] * Kfb[k][0][j] + Qux[1][i] * Kfb[k][1][j];
                        double v_ji = Qxx[j][i] + Qux[0][j] * Kfb[k][0][i] + Qux[1][j] * Kfb[k][1][i];
                        double sym = 0.5 * (v_ij + v_ji);
                        Vxx[i][j] = sym;
                        Vxx[j][i] = sym;
                    }
                }
            }

            /* ---- Forward line search over ALPHAS ---- */
            double best_J = J, best_base = base, best_viol = viol;
            int found = 0;
            for (int a_i = 0; a_i < NALPHAS; ++a_i) {
                const double alpha = ALPHAS[a_i];
                memcpy(X_cand, x0, NX * sizeof(double));
                for (int k = 0; k < N; ++k) {
                    const double *xck = X_cand + k * NX;
                    const double *xk = Xh + k * NX;
                    const double *uk = Uh + k * NU;
                    double *uck = U_cand + k * NU;
                    double u0 = uk[0] + alpha * kff[k][0];
                    double u1 = uk[1] + alpha * kff[k][1];
                    for (int j = 0; j < NX; ++j) {
                        double dxj = xck[j] - xk[j];
                        u0 += Kfb[k][0][j] * dxj;
                        u1 += Kfb[k][1][j] * dxj;
                    }
                    uck[0] = u0;
                    uck[1] = u1;
                    dyn_step(p, xck, uck, X_cand + (k + 1) * NX);
                }
                double cJ, cbase, cviol;
                eval_traj_cost(p, h, X_cand, U_cand, lam_h, mu_h, lamT_h, muT_h,
                               &cJ, &cbase, &cviol, c_cand, cT_cand);
                if (cJ < best_J) {
                    best_J = cJ;
                    best_base = cbase;
                    best_viol = cviol;
                    found = 1;
                    memcpy(X_best, X_cand, (size_t)(N + 1) * NX * sizeof(double));
                    memcpy(U_best, U_cand, (size_t)N * NU * sizeof(double));
                    memcpy(c_best, c_cand, (size_t)N * (size_t)nc * sizeof(double));
                    memcpy(cT_best, cT_cand, (size_t)ncT * sizeof(double));
                }
            }

            if (found) {
                memcpy(Xh, X_best, (size_t)(N + 1) * NX * sizeof(double));
                memcpy(Uh, U_best, (size_t)N * NU * sizeof(double));
                memcpy(c_cur, c_best, (size_t)N * (size_t)nc * sizeof(double));
                memcpy(cT_cur, cT_best, (size_t)ncT * sizeof(double));
                J = best_J;
                base = best_base;
                viol = best_viol;
                reg = reg / 3.0;
                if (reg < p->reg0) reg = p->reg0;
            } else {
                reg = reg * 10.0;
                if (reg > 1e3) reg = 1e3;
            }
        }

        /* ---- PHR multiplier & penalty update ---- */
        const int n_total = N * nc;
        for (int i = 0; i < n_total; ++i) {
            double ci = c_cur[i];
            double mi = mu_h[i];
            double nl = lam_h[i] + mi * ci;
            lam_h[i] = nl > 0.0 ? nl : 0.0;
            if (ci > 1e-3) {
                double nm = mi * p->mu_grow;
                mu_h[i] = nm < p->mu_max ? nm : p->mu_max;
            }
        }
        for (int i = 0; i < ncT; ++i) {
            double ci = cT_cur[i];
            double mi = muT_h[i];
            double nl = lamT_h[i] + mi * ci;
            lamT_h[i] = nl > 0.0 ? nl : 0.0;
            if (ci > 1e-3) {
                double nm = mi * p->mu_grow;
                muT_h[i] = nm < p->mu_max ? nm : p->mu_max;
            }
        }

        reg_all[h] = reg;
        J_out[h] = J;
        base_out[h] = base;
        viol_out[h] = viol;
    }

    free(c_cur); free(cT_cur); free(c_cand); free(cT_cand);
    free(X_cand); free(U_cand); free(X_best); free(U_best); free(c_best); free(cT_best);
    return 0;
}

int nmpc_rollout_batch(const NmpcSpec *p, const double *x0_all, const double *U_all, double *X_all) {
    const int H = p->H, N = p->N;
    for (int h = 0; h < H; ++h) {
        const double *x0 = x0_all + h * NX;
        const double *Uh = U_all + h * N * NU;
        double *Xh = X_all + h * (N + 1) * NX;
        memcpy(Xh, x0, NX * sizeof(double));
        for (int k = 0; k < N; ++k) {
            dyn_step(p, Xh + k * NX, Uh + k * NU, Xh + (k + 1) * NX);
        }
    }
    return 0;
}

int nmpc_total_cost_batch(const NmpcSpec *p,
                          const double *X_all,
                          const double *U_all,
                          const double *lam_all,
                          const double *mu_all,
                          const double *lamT_all,
                          const double *muT_all,
                          double *J_out,
                          double *base_out,
                          double *viol_out,
                          double *c_all,
                          double *cT_all) {
    const int H = p->H, N = p->N, nc = p->nc, ncT = p->ncT;
    if (nc > 256 || N > 128 || p->n_circles > 8) return -1;
    for (int h = 0; h < H; ++h) {
        eval_traj_cost(p, h,
                       X_all + h * (N + 1) * NX,
                       U_all + h * N * NU,
                       lam_all + h * N * nc,
                       mu_all + h * N * nc,
                       lamT_all + h * ncT,
                       muT_all + h * ncT,
                       &J_out[h], &base_out[h], &viol_out[h],
                       c_all + h * N * nc,
                       cT_all + h * ncT);
    }
    return 0;
}

