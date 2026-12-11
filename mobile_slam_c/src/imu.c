#include "imu.h"

#include <math.h>
#include <string.h>

#define HISTORY_TRIM 1000 /* when the history is full, drop this many of the oldest entries */

void imu_init(ImuOrientation *imu, Quat extrinsic) {
    memset(imu, 0, sizeof *imu);
    imu->R_bi = extrinsic;
    imu->init_samples = 100;
    imu->kp = 1.0;
    imu->accel_tol = 1.5;
    imu->history_cap = 12000; /* ~2 minutes at 100 Hz */
    imu->rot = quat_identity();
    imu->hist_t = (double *)xmalloc((imu->history_cap + 1) * sizeof(double));
    imu->hist_q = (Quat *)xmalloc((imu->history_cap + 1) * sizeof(Quat));
}

void imu_free(ImuOrientation *imu) {
    free(imu->hist_t);
    free(imu->hist_q);
    imu->hist_t = NULL;
    imu->hist_q = NULL;
    imu->hist_n = 0;
}

double imu_first_time(const ImuOrientation *imu) { return imu->hist_n ? imu->hist_t[0] : INFINITY; }
double imu_last_time(const ImuOrientation *imu) { return imu->hist_n ? imu->hist_t[imu->hist_n - 1] : -INFINITY; }

/* Append the current estimate to the history; if it overflows, discard the oldest block. */
static void push_history(ImuOrientation *imu, double t) {
    imu->hist_t[imu->hist_n] = t;
    imu->hist_q[imu->hist_n] = imu->rot;
    imu->hist_n++;
    if (imu->hist_n > imu->history_cap) {
        size_t keep = imu->hist_n - HISTORY_TRIM;
        memmove(imu->hist_t, imu->hist_t + HISTORY_TRIM, keep * sizeof(double));
        memmove(imu->hist_q, imu->hist_q + HISTORY_TRIM, keep * sizeof(Quat));
        imu->hist_n = keep;
    }
}

/* Start-up: average `init_samples` samples taken while the board is still. */
static void init_step(ImuOrientation *imu, double t, Vec3 a, Vec3 w) {
    if (RAD2DEG(v3_norm(w)) > 15.0) { /* being moved: restart the still-window */
        imu->init_count = 0;
        imu->init_sum_a = imu->init_sum_w = v3(0, 0, 0);
        return;
    }
    imu->init_sum_a = v3_add(imu->init_sum_a, a);
    imu->init_sum_w = v3_add(imu->init_sum_w, w);
    if (++imu->init_count < imu->init_samples) return;

    Vec3 a_mean = v3_scale(imu->init_sum_a, 1.0 / imu->init_count);
    imu->bias = v3_scale(imu->init_sum_w, 1.0 / imu->init_count);   /* still => whatever the gyro reads IS the bias */
    imu->rot = quat_taking(v3_scale(a_mean, 1.0 / v3_norm(a_mean)), v3(0, 0, 1));
    imu->last_t = t;
    imu->has_last = 1;
    imu->ready = 1;
    push_history(imu, t);
}

void imu_add_sample(ImuOrientation *imu, double t, Vec3 accel_mps2, Vec3 gyro_dps) {
    Vec3 a = quat_rotate(imu->R_bi, accel_mps2);
    Vec3 w = quat_rotate(imu->R_bi, v3_scale(gyro_dps, SLAM_PI / 180.0));

    if (!imu->ready) {
        init_step(imu, t, a, w);
        return;
    }

    double dt = t - imu->last_t;
    if (dt <= 0) return; /* out-of-order / duplicate sample */
    imu->last_t = t;
    if (dt > 0.2) dt = 0.2; /* after a dropout, don't integrate a huge step */

    Vec3 wc = v3_sub(w, imu->bias); /* bias-corrected rotation rate */
    double an = v3_norm(a);
    if (fabs(an - GRAVITY) < imu->accel_tol) {
        Vec3 up_pred = quat_rotate(quat_conj(imu->rot), v3(0, 0, 1)); /* where we THINK up is, in body axes */
        Vec3 up_meas = v3_scale(a, 1.0 / an);                         /* where the accelerometer says up is */
        wc = v3_add(wc, v3_scale(v3_cross(up_meas, up_pred), imu->kp)); /* spin the estimate toward measured up */
        Vec3 wb = v3_sub(w, imu->bias);
        if (v3_norm(wb) < DEG2RAD(1.0) && fabs(an - GRAVITY) < 0.3)    /* looks perfectly still: refine the bias */
            imu->bias = v3_add(imu->bias, v3_scale(wb, 0.002));
    }
    imu->rot = quat_normalize(quat_mul(imu->rot, quat_from_rotvec(v3_scale(wc, dt))));
    push_history(imu, t);
}

Quat imu_rotation_at(const ImuOrientation *imu, double t) {
    size_t n = imu->hist_n;
    if (n == 0) return quat_identity();
    if (t <= imu->hist_t[0]) return imu->hist_q[0];       /* clamp: never extrapolate */
    if (t >= imu->hist_t[n - 1]) return imu->hist_q[n - 1];

    /* binary search: find i such that hist_t[i] <= t < hist_t[i+1] */
    size_t lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        size_t mid = lo + (hi - lo) / 2;
        if (imu->hist_t[mid] <= t) lo = mid; else hi = mid;
    }
    double frac = (t - imu->hist_t[lo]) / (imu->hist_t[lo + 1] - imu->hist_t[lo]);
    return quat_slerp(imu->hist_q[lo], imu->hist_q[lo + 1], frac);
}
