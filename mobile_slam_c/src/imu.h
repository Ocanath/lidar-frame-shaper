/*
 * imu.h - IMU orientation estimate with a time-indexed history.
 *
 * A Mahony-style complementary filter on a rotation (body -> world, world z = up):
 *   * gyro integration gives fast, smooth rotation,
 *   * gravity (accelerometer, only trusted when |a| is close to 1 g) pulls roll and pitch back
 *     toward truth, so tilt never drifts,
 *   * yaw has no absolute reference, so it drifts slowly (the LiDAR scan matching fixes yaw).
 *
 * Hold the scanner still for ~1 s at start-up: that window measures the gyro bias and the
 * initial tilt. Every filtered orientation is stored with its timestamp so the mapper can ask
 * "what was the orientation at time t?" (spherical interpolation) to deskew a scan.
 */
#ifndef IMU_H
#define IMU_H

#include "slam_math.h"

#define GRAVITY 9.80665

typedef struct {
    /* configuration */
    Quat R_bi;              /* IMU axes -> scanner base axes (the "extrinsic") */
    int init_samples;       /* still samples to average at start-up */
    double kp;              /* how strongly gravity pulls the estimate (1/s) */
    double accel_tol;       /* trust the accelerometer only if | |a| - g | < this (m/s^2) */
    size_t history_cap;

    /* filter state */
    int ready;              /* start-up calibration finished? */
    Vec3 bias;              /* gyro bias, rad/s, base frame */
    Quat rot;               /* current orientation, base -> world */
    int has_last;
    double last_t;

    /* start-up accumulators (running sums instead of storing every sample) */
    int init_count;
    Vec3 init_sum_a, init_sum_w;

    /* history: timestamps and orientations, oldest first */
    double *hist_t;
    Quat *hist_q;
    size_t hist_n;
} ImuOrientation;

/* `extrinsic` rotates IMU-frame vectors into the base frame. */
void imu_init(ImuOrientation *imu, Quat extrinsic);
void imu_free(ImuOrientation *imu);

/* Feed one sample: t in local seconds, accel in m/s^2, gyro in deg/s (both in IMU axes). */
void imu_add_sample(ImuOrientation *imu, double t, Vec3 accel_mps2, Vec3 gyro_dps);

/* Time range covered by the history (+inf / -inf when empty). */
double imu_first_time(const ImuOrientation *imu);
double imu_last_time(const ImuOrientation *imu);

/* Orientation (base -> world) at time t, interpolated; clamped to the covered range. */
Quat imu_rotation_at(const ImuOrientation *imu, double t);

#endif
