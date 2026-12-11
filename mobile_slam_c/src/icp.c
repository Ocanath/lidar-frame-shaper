#include "icp.h"

#include <float.h>
#include <string.h>

void icp_params_default(IcpParams *p) {
    p->corr_schedule[0] = 0.6;
    p->corr_schedule[1] = 0.3;
    p->corr_schedule[2] = 0.15;
    p->corr_schedule[3] = 0.0;
    p->n_stages = 3;
    p->iters_per_stage = 8;
    p->sigma_d = 0.05;
    p->sigma_r = DEG2RAD(0.5);
    p->sigma_t = 0.3;
    p->huber_k = 0.10;
}

/* ---- Target ---------------------------------------------------------------------------- */
void target_init(Target *t) { memset(t, 0, sizeof *t); }

void target_free(Target *t) {
    pc_free(&t->pts);
    free(t->normals);
    t->normals = NULL;
    if (t->valid) kd_free(&t->tree);
    t->valid = 0;
}

/* Surface normal at a point = the direction in which the neighbouring points vary LEAST
 * (the eigenvector of the neighbourhood's covariance matrix with the smallest eigenvalue). */
static Vec3 estimate_normal(const KdTree *tree, const Vec3 *pts, size_t i, double radius, int max_nn,
                            int *nn_idx, double *nn_d2) {
    int cnt = kd_knn_radius(tree, pts[i], radius, max_nn, nn_idx, nn_d2);
    if (cnt < 3) return v3(0, 0, 1); /* too few neighbours to define a plane */

    Vec3 mean = v3(0, 0, 0);
    for (int k = 0; k < cnt; k++) mean = v3_add(mean, pts[nn_idx[k]]);
    mean = v3_scale(mean, 1.0 / cnt);

    double c[6] = {0, 0, 0, 0, 0, 0}; /* xx xy xz yy yz zz */
    for (int k = 0; k < cnt; k++) {
        Vec3 d = v3_sub(pts[nn_idx[k]], mean);
        c[0] += d.x * d.x; c[1] += d.x * d.y; c[2] += d.x * d.z;
        c[3] += d.y * d.y; c[4] += d.y * d.z; c[5] += d.z * d.z;
    }
    Mat3 S = {{c[0], c[1], c[2], c[1], c[3], c[4], c[2], c[4], c[5]}};
    double ev[3];
    Mat3 V;
    sym3_eigen(&S, ev, &V);
    return v3(V.m[0], V.m[3], V.m[6]); /* column 0 = eigenvector of the smallest eigenvalue */
}

void target_build(Target *t, PointCloud *cloud, double normal_radius, int max_nn) {
    target_free(t);
    t->pts = *cloud;       /* take over the buffer */
    pc_init(cloud);
    size_t n = t->pts.n;
    t->normals = (Vec3 *)xmalloc(n * sizeof(Vec3));
    kd_build(&t->tree, t->pts.p, n);
    t->valid = 1;

    int *nn_idx = (int *)xmalloc((size_t)max_nn * sizeof(int));
    double *nn_d2 = (double *)xmalloc((size_t)max_nn * sizeof(double));
    for (size_t i = 0; i < n; i++)
        t->normals[i] = estimate_normal(&t->tree, t->pts.p, i, normal_radius, max_nn, nn_idx, nn_d2);
    free(nn_idx);
    free(nn_d2);
}

/* ---- registration ---------------------------------------------------------------------- */
IcpResult icp_register(const Vec3 *src, size_t n_src, const Target *tgt, Pose T_pred, const IcpParams *prm) {
    Mat3 R_pred = T_pred.R;
    Vec3 t_pred = T_pred.t;
    Mat3 R = R_pred;
    Vec3 t = t_pred;
    const double w_d = 1.0 / (prm->sigma_d * prm->sigma_d);
    const double inv_sr2 = 1.0 / (prm->sigma_r * prm->sigma_r);
    const double inv_st2 = 1.0 / (prm->sigma_t * prm->sigma_t);

    double md = prm->corr_schedule[prm->n_stages - 1];
    for (int stage = 0; stage < prm->n_stages; stage++) {
        md = prm->corr_schedule[stage];
        for (int iter = 0; iter < prm->iters_per_stage; iter++) {
            double A[36] = {0}, b[6] = {0};
            size_t n_ok = 0;

            for (size_t i = 0; i < n_src; i++) {
                Vec3 pw = v3_add(mat3_apply(&R, src[i]), t);       /* source point in map coordinates */
                double d2;
                int j = kd_nearest(&tgt->tree, pw, md, &d2);       /* closest map point */
                if (j < 0) continue;
                n_ok++;

                Vec3 n_w = tgt->normals[j];
                double r = v3_dot(n_w, v3_sub(pw, tgt->pts.p[j])); /* signed distance to the map's tangent plane */
                Vec3 n_b = mat3_apply_t(&R, n_w);                  /* the normal expressed in the scan's frame */
                double ar = fabs(r);
                double w = (ar < prm->huber_k ? 1.0 : prm->huber_k / ar) * w_d; /* Huber weight x 1/sigma^2 */

                Vec3 c = v3_cross(src[i], n_b);                    /* d r / d(rotation) */
                double J[6] = {c.x, c.y, c.z, n_b.x, n_b.y, n_b.z}; /* d r / d(translation) = n_b */
                for (int a = 0; a < 6; a++) {                      /* A += w J J^T ;  b -= w J r */
                    double wj = w * J[a];
                    for (int k = a; k < 6; k++) A[6 * a + k] += wj * J[k];
                    b[a] -= wj * r;
                }
            }
            if (n_ok < 30) break; /* too little overlap at this distance: go on to the next stage */

            for (int a = 0; a < 6; a++)                            /* mirror the upper triangle */
                for (int k = 0; k < a; k++) A[6 * a + k] = A[6 * k + a];

            /* soft priors around the prediction */
            Mat3 Rrel = mat3_mul(mat3_transpose(R_pred), R);
            Vec3 omega_cur = mat3_to_rotvec(Rrel);
            Vec3 t_err = mat3_apply_t(&R, v3_sub(t, t_pred));
            for (int a = 0; a < 3; a++) {
                A[6 * a + a] += inv_sr2;
                A[6 * (a + 3) + (a + 3)] += inv_st2;
            }
            b[0] -= omega_cur.x * inv_sr2; b[1] -= omega_cur.y * inv_sr2; b[2] -= omega_cur.z * inv_sr2;
            b[3] -= t_err.x * inv_st2;     b[4] -= t_err.y * inv_st2;     b[5] -= t_err.z * inv_st2;

            if (!lin_solve(A, b, 6)) break; /* singular (cannot happen with priors, but be safe) */
            Vec3 d_rot = v3(b[0], b[1], b[2]), d_trans = v3(b[3], b[4], b[5]);

            t = v3_add(t, mat3_apply(&R, d_trans));                /* update uses the OLD R */
            R = mat3_mul(R, mat3_from_rotvec(d_rot));
            if (v3_norm(d_trans) < 1e-4 && v3_norm(d_rot) < 1e-5) break; /* converged */
        }
    }

    /* final statistics at the tightest correspondence distance */
    IcpResult res;
    res.T.R = R;
    res.T.t = t;
    size_t n_in = 0;
    double sum_r2 = 0.0;
    for (size_t i = 0; i < n_src; i++) {
        Vec3 pw = v3_add(mat3_apply(&R, src[i]), t);
        double d2;
        int j = kd_nearest(&tgt->tree, pw, md, &d2);
        if (j < 0) continue;
        double r = v3_dot(tgt->normals[j], v3_sub(pw, tgt->pts.p[j]));
        sum_r2 += r * r;
        n_in++;
    }
    res.n_inliers = n_in;
    res.rmse = n_in ? sqrt(sum_r2 / (double)n_in) : INFINITY;
    res.fraction = (double)n_in / (double)(n_src > 0 ? n_src : 1);
    return res;
}
