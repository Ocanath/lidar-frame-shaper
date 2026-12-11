#include "mapper.h"

#include <math.h>
#include <string.h>

/* Python-style modulo: result in [0, b) even for negative a. */
static double pymod(double a, double b) {
    double r = fmod(a, b);
    return r < 0 ? r + b : r;
}

/* ---- Scan / ScanAssembler -------------------------------------------------------------- */
void scan_free(Scan *s) {
    free(s->pts);
    free(s->times);
    free(s->motor);
    memset(s, 0, sizeof *s);
}

void scan_assembler_init(ScanAssembler *a, double period) {
    memset(a, 0, sizeof *a);
    a->period = period;
}

void scan_assembler_free(ScanAssembler *a) {
    free(a->pts);
    free(a->t);
    free(a->m);
    memset(a, 0, sizeof *a);
}

int scan_assembler_add(ScanAssembler *a, const Vec3 *pts, const double *times, const double *motor,
                       size_t n, double rx_s, Scan *out) {
    if (n == 0) return 0;

    if (a->n + n > a->cap) { /* grow the three parallel arrays together */
        size_t want = a->n + n;
        size_t cap = a->cap ? a->cap * 2 : (a->hint > 4096 ? a->hint + a->hint / 8 : 4096);
        while (cap < want) cap *= 2;
        a->pts = (Vec3 *)xrealloc(a->pts, cap * sizeof(Vec3));
        a->t = (double *)xrealloc(a->t, cap * sizeof(double));
        a->m = (double *)xrealloc(a->m, cap * sizeof(double));
        a->cap = cap;
    }
    memcpy(a->pts + a->n, pts, n * sizeof(Vec3));
    memcpy(a->t + a->n, times, n * sizeof(double));
    memcpy(a->m + a->n, motor, n * sizeof(double));
    a->n += n;

    double tmin = times[0], tmax = times[0];
    for (size_t i = 1; i < n; i++) {
        if (times[i] < tmin) tmin = times[i];
        if (times[i] > tmax) tmax = times[i];
    }
    if (!a->has_t0) { a->t0 = tmin; a->has_t0 = 1; }
    if (tmax - a->t0 < a->period) return 0; /* not a full scan yet */

    /* A full scan: hand the buffers to the caller and start a fresh, empty assembler. */
    out->pts = a->pts;
    out->times = a->t;
    out->motor = a->m;
    out->n = a->n;
    out->rx_s = rx_s;
    out->t_start = out->t_end = out->times[0];
    for (size_t i = 1; i < out->n; i++) {
        if (out->times[i] < out->t_start) out->t_start = out->times[i];
        if (out->times[i] > out->t_end) out->t_end = out->times[i];
    }
    a->hint = a->n;
    a->pts = NULL;
    a->t = a->m = NULL;
    a->n = a->cap = 0;
    a->has_t0 = 0;
    return 1;
}

/* ---- Mapper ---------------------------------------------------------------------------- */
void mapper_config_default(MapperConfig *c) {
    c->voxel_icp = 0.15;
    c->voxel_map = 0.10;
    c->min_range = 0.8;
    c->max_range = 30.0;
    c->target_radius = 15.0;
    c->target_refresh = 2;
    c->min_fitness = 0.15;
    c->min_inliers = 150;
    c->max_rmse = 0.10;
    c->max_jump_m = 0.5;
    c->max_jump_deg = 5.0;
    icp_params_default(&c->icp);
    c->tilt_gain = 0.10;
    c->min_points = 200;
    c->init_coverage = 0.9;
    c->init_bins = 36;
    c->init_sigma_t = 0.02;
    c->deskew = 1;
    c->normal_radius_factor = 3.0;
    c->normal_max_nn = 30;
}

void mapper_init(Mapper *m, const MapperConfig *cfg) {
    memset(m, 0, sizeof *m);
    m->cfg = *cfg;
    m->T = pose_identity();
    m->R_imu_prev = quat_identity();
    voxelgrid_init(&m->map, cfg->voxel_map);
    m->cov = (unsigned char *)xcalloc((size_t)cfg->init_bins, 1);
    target_init(&m->target);
    m->slam_enabled = 1;
}

void mapper_set_slam(Mapper *m, int on) {
    on = on ? 1 : 0;
    if (on == m->slam_enabled) return;
    m->slam_enabled = on;
    if (on) {
        m->v = v3(0, 0, 0);                       /* we may have been sitting still for a long time */
        m->since_target = m->cfg.target_refresh;  /* the map grew while fixed: rebuild the ICP target */
        m->lost_streak = 0;
    }
}

void mapper_free(Mapper *m) {
    voxelgrid_free(&m->map);
    free(m->traj);
    free(m->cov);
    target_free(&m->target);
    memset(m, 0, sizeof *m);
}

double mapper_init_coverage(const Mapper *m) { return (double)m->cov_count / m->cfg.init_bins; }
int mapper_initialized(const Mapper *m) { return mapper_init_coverage(m) >= m->cfg.init_coverage; }

void mapper_map_points(const Mapper *m, PointCloud *out) { voxelgrid_to_cloud(&m->map, out); }

/* Rebuild the ICP target (nearby map points, thinned, with normals) every few scans. */
static void maybe_refresh_target(Mapper *m, Vec3 center) {
    const MapperConfig *cfg = &m->cfg;
    if (m->target.valid && m->since_target < cfg->target_refresh) return;
    if (m->map.used == 0) return;

    VoxelGrid thin;
    voxelgrid_init(&thin, cfg->voxel_icp);
    for (size_t i = 0; i < m->map.cap; i++) {
        const VoxelCell *c = &m->map.cells[i];
        if (c->key < 0) continue;
        Vec3 p = v3(c->sx / c->count, c->sy / c->count, c->sz / c->count);
        if (v3_norm(v3_sub(p, center)) < cfg->target_radius) voxelgrid_add(&thin, p);
    }
    PointCloud pc;
    pc_init(&pc);
    voxelgrid_to_cloud(&thin, &pc);
    voxelgrid_free(&thin);
    target_build(&m->target, &pc, cfg->voxel_icp * cfg->normal_radius_factor, cfg->normal_max_nn);
    m->since_target = 0;
}

/* Rotate the pose slightly so the IMU's "up" lands on map +z. */
static Pose tilt_correct(const Mapper *m, Pose T, Quat R_imu_ref) {
    Vec3 up_body = quat_rotate(quat_conj(R_imu_ref), v3(0, 0, 1));
    Vec3 up_map = mat3_apply(&T.R, up_body);
    Vec3 axis = v3_cross(up_map, v3(0, 0, 1));
    double s = v3_norm(axis);
    if (s < 1e-9) return T;
    double angle = atan2(s, up_map.z);
    Mat3 corr = mat3_from_rotvec(v3_scale(axis, angle * m->cfg.tilt_gain / s));
    T.R = mat3_mul(corr, T.R);
    return T;
}

/* Undo motion smear: express every point as if it had all been measured at t_ref. */
static void deskew(Vec3 *out, const Vec3 *pts, const double *times, size_t n, double t_ref,
                   const ImuOrientation *imu, const Pose *T_pred, Vec3 v_map, int first) {
    Quat q_ref_inv = quat_conj(imu_rotation_at(imu, t_ref));
    Vec3 v_body = first ? v3(0, 0, 0) : mat3_apply_t(&T_pred->R, v_map); /* constant-velocity translation */
    for (size_t i = 0; i < n; i++) {
        Quat rel = quat_mul(q_ref_inv, imu_rotation_at(imu, times[i])); /* body(t_i) -> body(t_ref) */
        Vec3 p = quat_rotate(rel, pts[i]);
        out[i] = v3_add(p, v3_scale(v_body, times[i] - t_ref));
    }
}

static void add_to_map(Mapper *m, const Vec3 *pts_base, size_t n) {
    for (size_t i = 0; i < n; i++) voxelgrid_add(&m->map, pose_apply(&m->T, pts_base[i]));
}

void mapper_process(Mapper *m, const Scan *scan, const ImuOrientation *imu, PoseEstimate *out) {
    const MapperConfig *cfg = &m->cfg;
    const double t_ref = scan_t_ref(scan);

    /* 0. keep only returns in the useful range band */
    Vec3 *pts = (Vec3 *)xmalloc(scan->n * sizeof(Vec3));
    double *times = (double *)xmalloc(scan->n * sizeof(double));
    double *motor = (double *)xmalloc(scan->n * sizeof(double));
    size_t np = 0;
    for (size_t i = 0; i < scan->n; i++) {
        double r = v3_norm(scan->pts[i]);
        if (r > cfg->min_range && r < cfg->max_range) {
            pts[np] = scan->pts[i];
            times[np] = scan->times[i];
            motor[np] = scan->motor[i];
            np++;
        }
    }
    const int initializing = !mapper_initialized(m);
    if (np < (size_t)cfg->min_points) {
        out->t = t_ref; out->T = m->T; out->ok = 0; out->fitness = 0; out->rmse = 0; out->n_points = np;
        free(pts); free(times); free(motor);
        return;
    }

    const int use_imu = (imu != NULL);
    const int slam = m->slam_enabled;
    Quat R_imu_ref = use_imu ? imu_rotation_at(imu, t_ref) : quat_identity();

    /* 1. predict */
    const int first = !m->has_prev;
    Pose T_pred = m->T;
    if (first) {
        T_pred = pose_identity();
        if (use_imu) T_pred.R = quat_to_mat3(R_imu_ref); /* map z = up from the very first scan */
    } else if (!slam) {
        /* fixed: the scanner is assumed not to move, so the pose stays exactly where it is */
    } else {
        double dt = t_ref - m->t_prev;
        if (use_imu && m->has_imu_prev) {
            Quat d_rot = quat_mul(quat_conj(m->R_imu_prev), R_imu_ref);
            T_pred.R = mat3_mul(m->T.R, quat_to_mat3(d_rot));
        }
        double dt_c = dt < 0 ? 0 : (dt > 1.0 ? 1.0 : dt);
        T_pred.t = v3_add(m->T.t, v3_scale(m->v, dt_c));
    }

    /* 2. deskew */
    Vec3 *pts_d = (Vec3 *)xmalloc(np * sizeof(Vec3));
    if (slam && use_imu && cfg->deskew) deskew(pts_d, pts, times, np, t_ref, imu, &T_pred, m->v, first);
    else memcpy(pts_d, pts, np * sizeof(Vec3));

    VoxelGrid g;                 /* thin the scan to one point per voxel for registration */
    voxelgrid_init(&g, cfg->voxel_icp);
    for (size_t i = 0; i < np; i++) voxelgrid_add(&g, pts_d[i]);
    PointCloud src;
    pc_init(&src);
    voxelgrid_to_cloud(&g, &src);
    voxelgrid_free(&g);

    /* 3./4. register (prior-aware point-to-plane ICP) and sanity-check */
    int ok = 1;
    double fitness = 1.0, rmse = 0.0;
    Pose T_new = T_pred;
    if (!first && slam) {
        maybe_refresh_target(m, T_pred.t);
        if (src.n < 50 || !m->target.valid || m->target.pts.n < 50) {
            ok = 0;
            fitness = 0.0;
        } else {
            IcpParams prm = cfg->icp;
            if (initializing) prm.sigma_t = cfg->init_sigma_t;
            IcpResult res = icp_register(src.p, src.n, &m->target, T_pred, &prm);
            fitness = res.fraction;
            rmse = res.rmse;
            Vec3 d_t = mat3_apply_t(&T_pred.R, v3_sub(res.T.t, T_pred.t));          /* correction, in the predicted frame */
            Mat3 d_R = mat3_mul(mat3_transpose(T_pred.R), res.T.R);
            double jump_m = v3_norm(d_t);
            double jump_deg = RAD2DEG(quat_angle(quat_from_mat3(d_R)));
            int good_fit = (res.n_inliers >= (size_t)cfg->min_inliers && fitness >= cfg->min_fitness &&
                            rmse <= cfg->max_rmse);
            /* While initializing the pose is pinned, so keep growing the map even on a weak fit. */
            ok = ((good_fit || initializing) && jump_m <= cfg->max_jump_m && jump_deg <= cfg->max_jump_deg);
            if (ok) T_new = res.T;
        }
    }

    /* 5. tilt correction toward gravity */
    if (ok && use_imu && !first && slam) T_new = tilt_correct(m, T_new, R_imu_ref);

    /* state update */
    if (ok) {
        m->lost_streak = 0;
        if (!first) {
            double dt = t_ref - m->t_prev;
            if (initializing || !slam) {
                m->v = v3(0, 0, 0);
            } else if (dt > 1e-3) {
                Vec3 v_new = v3_scale(v3_sub(T_new.t, m->T.t), 1.0 / dt);
                m->v = v3_add(v3_scale(m->v, 0.5), v3_scale(v_new, 0.5)); /* smooth the velocity estimate */
            }
        }
    } else {
        m->lost_streak++;
        m->v = v3_scale(m->v, 0.9);
    }

    m->T = T_new;
    m->t_prev = t_ref;
    m->has_prev = 1;
    m->R_imu_prev = R_imu_ref;
    m->has_imu_prev = use_imu;
    m->n_scans++;
    if (m->traj_n == m->traj_cap) {
        m->traj_cap = m->traj_cap ? m->traj_cap * 2 : 256;
        m->traj = (TrajEntry *)xrealloc(m->traj, m->traj_cap * sizeof(TrajEntry));
    }
    m->traj[m->traj_n].t = t_ref;
    m->traj[m->traj_n].T = m->T;
    m->traj[m->traj_n].ok = ok;
    m->traj_n++;

    if (ok) {
        add_to_map(m, pts_d, np);
        m->since_target++;
        for (size_t i = 0; i < np; i++) { /* a plane at motor angle a and a+pi is the same plane: use a mod pi */
            double frac = pymod(motor[i], SLAM_PI) / SLAM_PI;
            int bin = (int)(frac * cfg->init_bins) % cfg->init_bins;
            if (!m->cov[bin]) { m->cov[bin] = 1; m->cov_count++; }
        }
    }

    out->t = t_ref;
    out->T = m->T;
    out->ok = ok;
    out->fitness = fitness;
    out->rmse = rmse;
    out->n_points = src.n;

    pc_free(&src);
    free(pts); free(times); free(motor); free(pts_d);
}
