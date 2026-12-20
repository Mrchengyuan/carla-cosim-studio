/*
 * Fast C99 CPU rollout kernel for controllers/kmppi (exact FP64 parity with
 * prediction_model.BicycleModel.step + kmppi_controller.build_kmppi + kmppi_gpu.py).
 */
#include <math.h>
#include <stddef.h>

static inline double pac(double alpha, double B, double C, double D, double E) {
    double Ba = B * alpha;
    return D * sin(C * atan(Ba - E * (Ba - atan(Ba))));
}

static inline double clipd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/*
 * p[28]: action_dt, act_min0, act_min1, act_max0, act_max1, rate_w0, rate_w1,
 *        dt, ax_max, delta_max, a, b, m, I, fls, rls, By, Cy, Dy, Ey, Q0..Q5, R0, R1
 * seq: (K, T, 2), x0: (6,), a0: (2,), ref: (T, 6), cost: (K,), xy: (T, K, 2) if record else NULL
 */
void kmppi_rollout_cpu(const double *seq,
                       const double *x0,
                       const double *a0,
                       const double *ref,
                       const double *p,
                       double *cost,
                       double *xy,
                       int K,
                       int T,
                       int record) {
    const double adt = p[0];
    const double amin0 = p[1], amin1 = p[2], amax0 = p[3], amax1 = p[4];
    const double rw0 = p[5], rw1 = p[6];
    const double dt = p[7], ax_max = p[8], delta_max = p[9];
    const double a = p[10], b = p[11], m = p[12], I = p[13];
    const double inv_m = 1.0 / m, inv_I = 1.0 / I;
    const double fls2 = 2.0 * p[14], rls2 = 2.0 * p[15];
    const double By = p[16], Cy = p[17], Dy = p[18], Ey = p[19];
    const double Q0 = p[20], Q1 = p[21], Q2 = p[22], Q3 = p[23], Q4 = p[24], Q5 = p[25];
    const double R0 = p[26], R1 = p[27];

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int k = 0; k < K; ++k) {
        double X = x0[0], Y = x0[1], yaw = x0[2], vx0 = x0[3], vy = x0[4], r = x0[5];
        double act0 = a0[0], act1 = a0[1], c = 0.0;
        const double *seq_k = seq + (size_t)k * (size_t)T * 2;
        for (int t = 0; t < T; ++t) {
            const double u0 = seq_k[t * 2], u1 = seq_k[t * 2 + 1];
            act0 = clipd(act0 + adt * u0, amin0, amax0);
            act1 = clipd(act1 + adt * u1, amin1, amax1);
            c = c + (u0 * u0 * rw0 + u1 * u1 * rw1);

            const double vx = vx0 > 0.5 ? vx0 : 0.5;
            const double ax = clipd(act0, -ax_max, ax_max);
            const double delta = clipd(act1, -delta_max, delta_max);
            const double alpha_f = delta - atan2(vy + a * r, vx);
            const double alpha_r = -atan2(vy - b * r, vx);
            const double Fy_f = fls2 * pac(alpha_f, By, Cy, Dy, Ey);
            const double Fy_r = rls2 * pac(alpha_r, By, Cy, Dy, Ey);
            const double Fx = m * ax;
            const double cd = cos(delta), sd = sin(delta);
            const double vx_dot = (Fx - Fy_f * sd + m * vy * r) * inv_m;
            const double vy_dot = (Fy_f * cd + Fy_r - m * vx * r) * inv_m;
            const double r_dot = (a * Fy_f * cd - b * Fy_r) * inv_I;
            const double cy = cos(yaw), sy = sin(yaw);
            const double x_dot = vx * cy - vy * sy;
            const double y_dot = vx * sy + vy * cy;

            X = X + dt * x_dot;
            Y = Y + dt * y_dot;
            const double yw = yaw + dt * r;
            yaw = atan2(sin(yw), cos(yw));
            const double vx_next = vx + dt * vx_dot;
            vx0 = vx_next > 0.0 ? vx_next : 0.0;
            vy = vy + dt * vy_dot;
            r = r + dt * r_dot;

            if (record) {
                const size_t idx = ((size_t)t * (size_t)K + (size_t)k) * 2;
                xy[idx] = X;
                xy[idx + 1] = Y;
            }

            const double *rf = ref + t * 6;
            const double d2 = yaw - rf[2];
            const double e0 = X - rf[0], e1 = Y - rf[1];
            const double e2 = atan2(sin(d2), cos(d2));
            const double e3 = vx0 - rf[3], e4 = vy - rf[4], e5 = r - rf[5];
            const double sq = e0 * e0 * Q0 + e1 * e1 * Q1 + e2 * e2 * Q2 +
                              e3 * e3 * Q3 + e4 * e4 * Q4 + e5 * e5 * Q5;
            c = c + (sq + (act0 * act0 * R0 + act1 * act1 * R1));
        }
        cost[k] = c;
    }
}

/*
 * Fused RBF interpolation + clipping + noise correction + rollout in one
 * OpenMP parallel pass (zero intermediate (K,T,2) allocation, zero OpenBLAS
 * thread contention).
 *
 * ps: (K, P, 2) perturbed_support (already bounded)
 * M:  (T, P)    interpolation_matrix
 * nom: (T, 2)   nominal_sequence
 * nom_w: (T, 2) lambda * nominal_sequence * inv_sigma
 * bounds[4]: umin0, umin1, umax0, umax1
 */
void kmppi_rollout_fused_cpu(const double *ps,
                             const double *M,
                             const double *nom,
                             const double *nom_w,
                             const double *bounds,
                             const double *x0,
                             const double *a0,
                             const double *ref,
                             const double *p,
                             double *cost,
                             double *xy,
                             int K,
                             int T,
                             int P,
                             int record) {
    const double umin0 = bounds[0], umin1 = bounds[1], umax0 = bounds[2], umax1 = bounds[3];
    const double adt = p[0];
    const double amin0 = p[1], amin1 = p[2], amax0 = p[3], amax1 = p[4];
    const double rw0 = p[5], rw1 = p[6];
    const double dt = p[7], ax_max = p[8], delta_max = p[9];
    const double a = p[10], b = p[11], m = p[12], I = p[13];
    const double inv_m = 1.0 / m, inv_I = 1.0 / I;
    const double fls2 = 2.0 * p[14], rls2 = 2.0 * p[15];
    const double By = p[16], Cy = p[17], Dy = p[18], Ey = p[19];
    const double Q0 = p[20], Q1 = p[21], Q2 = p[22], Q3 = p[23], Q4 = p[24], Q5 = p[25];
    const double R0 = p[26], R1 = p[27];

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int k = 0; k < K; ++k) {
        double X = x0[0], Y = x0[1], yaw = x0[2], vx0 = x0[3], vy = x0[4], r = x0[5];
        double act0 = a0[0], act1 = a0[1], c = 0.0, corr = 0.0;
        const double *ps_k = ps + (size_t)k * (size_t)P * 2;
        for (int t = 0; t < T; ++t) {
            const double *mt = M + (size_t)t * (size_t)P;
            double u0 = 0.0, u1 = 0.0;
            for (int j = 0; j < P; ++j) {
                const double w = mt[j];
                u0 += w * ps_k[j * 2];
                u1 += w * ps_k[j * 2 + 1];
            }
            u0 = clipd(u0, umin0, umax0);
            u1 = clipd(u1, umin1, umax1);
            corr += (u0 - nom[t * 2]) * nom_w[t * 2] + (u1 - nom[t * 2 + 1]) * nom_w[t * 2 + 1];

            act0 = clipd(act0 + adt * u0, amin0, amax0);
            act1 = clipd(act1 + adt * u1, amin1, amax1);
            c = c + (u0 * u0 * rw0 + u1 * u1 * rw1);

            const double vx = vx0 > 0.5 ? vx0 : 0.5;
            const double ax = clipd(act0, -ax_max, ax_max);
            const double delta = clipd(act1, -delta_max, delta_max);
            const double alpha_f = delta - atan2(vy + a * r, vx);
            const double alpha_r = -atan2(vy - b * r, vx);
            const double Fy_f = fls2 * pac(alpha_f, By, Cy, Dy, Ey);
            const double Fy_r = rls2 * pac(alpha_r, By, Cy, Dy, Ey);
            const double Fx = m * ax;
            const double cd = cos(delta), sd = sin(delta);
            const double vx_dot = (Fx - Fy_f * sd + m * vy * r) * inv_m;
            const double vy_dot = (Fy_f * cd + Fy_r - m * vx * r) * inv_m;
            const double r_dot = (a * Fy_f * cd - b * Fy_r) * inv_I;
            const double cy = cos(yaw), sy = sin(yaw);
            const double x_dot = vx * cy - vy * sy;
            const double y_dot = vx * sy + vy * cy;

            X = X + dt * x_dot;
            Y = Y + dt * y_dot;
            const double yw = yaw + dt * r;
            yaw = atan2(sin(yw), cos(yw));
            const double vx_next = vx + dt * vx_dot;
            vx0 = vx_next > 0.0 ? vx_next : 0.0;
            vy = vy + dt * vy_dot;
            r = r + dt * r_dot;

            if (record) {
                const size_t idx = ((size_t)t * (size_t)K + (size_t)k) * 2;
                xy[idx] = X;
                xy[idx + 1] = Y;
            }

            const double *rf = ref + t * 6;
            const double d2 = yaw - rf[2];
            const double e0 = X - rf[0], e1 = Y - rf[1];
            const double e2 = atan2(sin(d2), cos(d2));
            const double e3 = vx0 - rf[3], e4 = vy - rf[4], e5 = r - rf[5];
            const double sq = e0 * e0 * Q0 + e1 * e1 * Q1 + e2 * e2 * Q2 +
                              e3 * e3 * Q3 + e4 * e4 * Q4 + e5 * e5 * Q5;
            c = c + (sq + (act0 * act0 * R0 + act1 * act1 * R1));
        }
        cost[k] = c + corr;
    }
}
