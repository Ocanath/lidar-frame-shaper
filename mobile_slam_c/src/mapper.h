/*
 * mapper.h - scan assembly and LiDAR-inertial scan-to-map registration.
 *
 * Per scan (a chunk of ~0.5 s of points, already in the scanner base frame):
 *
 *   1. predict the new pose:  rotation from the IMU's relative rotation since the last scan,
 *                             translation from constant velocity (NOT double-integrated accel,
 *                             which drifts unusably);
 *   2. deskew:                every point is rotated by the IMU orientation change between its
 *                             firing time and the scan reference time (+ constant-velocity
 *                             translation), removing motion smear inside the scan;
 *   3. register:              coarse-to-fine point-to-plane ICP of the scan against a local
 *                             map, starting from the prediction;
 *   4. sanity-check:          reject results with low overlap or an implausible jump from the
 *                             prediction; fall back to the prediction and don't pollute the map;
 *   5. tilt correction:       nudge roll/pitch toward gravity as seen by the IMU, so tilt cannot
 *                             drift even though ICP alone has no idea which way is up.
 *
 * Start-up: the scanner spins a vertical-plane fan slowly about the motor axis, so until the
 * motor has swept ~180 degrees the map holds only some of the vertical planes and translation
 * cannot be pinned down by scan matching. Until `init_coverage` of that sweep has been seen,
 * translation is held still (tight prior) and the scanner must not be moved; rotation still
 * follows the IMU. Raising the motor RPM shortens this phase.
 *
 * SLAM off ("fixed" mode): steps 1-5 are skipped. The pose stays where it was (the leveled
 * start pose, or wherever it was when SLAM was switched off) and every scan goes straight into
 * the map. Use it with the scanner on a tripod; moving it would smear the map.
 *
 * Frames: "base" is the scanner body (z up along the motor axis); "map" is the base frame at the
 * first scan, leveled with gravity. A Pose T maps base -> map.
 */
#ifndef MAPPER_H
#define MAPPER_H

#include "icp.h"
#include "imu.h"
#include "pointcloud.h"
#include "slam_math.h"

/* ---- one scan: about 0.5 s of points ------------------------------------------------- */
typedef struct {
    Vec3 *pts;          /* n points, base frame, raw (not deskewed) */
    double *times;      /* n timestamps, local-clock seconds */
    double *motor;      /* n motor angles (rad) */
    size_t n;
    double rx_s;        /* local time the last contributing packet arrived */
    double t_start, t_end;
} Scan;

static inline double scan_t_ref(const Scan *s) { return 0.5 * (s->t_start + s->t_end); }
void scan_free(Scan *s);

/* Collects per-packet points until `period` seconds of data are available. */
typedef struct {
    double period;
    Vec3 *pts;
    double *t, *m;
    size_t n, cap;
    size_t hint;        /* size of the previous scan: pre-allocate about that much next time */
    int has_t0;
    double t0;
} ScanAssembler;

void scan_assembler_init(ScanAssembler *a, double period);
void scan_assembler_free(ScanAssembler *a);
/* Add one packet's points. Returns 1 when a scan is complete: *out then OWNS its arrays
 * (release with scan_free) and the assembler starts over. */
int scan_assembler_add(ScanAssembler *a, const Vec3 *pts, const double *times, const double *motor,
                       size_t n, double rx_s, Scan *out);

/* ---- the mapper ---------------------------------------------------------------------- */
typedef struct {
    double voxel_icp;       /* downsample size for registration clouds (m) */
    double voxel_map;       /* downsample size for the stored map (m) */
    double min_range;       /* drop returns closer than this (scanner body / motor) */
    double max_range;
    double target_radius;   /* local-map radius around the current position (m) */
    int target_refresh;     /* rebuild the ICP target every N scans */
    double min_fitness;     /* fraction of scan points that must find a map neighbour */
    int min_inliers;
    double max_rmse;        /* RMS point-to-plane residual of the inliers (m) */
    double max_jump_m;      /* max ICP correction of the prediction (translation) */
    double max_jump_deg;    /* ... and rotation (the IMU rotation prior is accurate) */
    IcpParams icp;
    double tilt_gain;       /* fraction of the gravity tilt error removed per scan */
    int min_points;
    double init_coverage;   /* fraction of the 180-degree motor sweep needed before moving */
    int init_bins;
    double init_sigma_t;    /* translation prior (m) while initializing: effectively pinned */
    int deskew;
    double normal_radius_factor; /* normals use neighbours within factor * voxel_icp */
    int normal_max_nn;
} MapperConfig;

void mapper_config_default(MapperConfig *c);

typedef struct {
    double t;
    Pose T;                 /* base -> map */
    int ok;                 /* 0 = ICP rejected, pose is the IMU/velocity prediction */
    double fitness, rmse;
    size_t n_points;
} PoseEstimate;

typedef struct {
    double t;
    Pose T;
    int ok;
} TrajEntry;

typedef struct {
    MapperConfig cfg;
    Pose T;                 /* current pose estimate */
    Vec3 v;                 /* current velocity estimate (map frame, m/s) */
    int has_prev;
    double t_prev;
    Quat R_imu_prev;
    int has_imu_prev;
    VoxelGrid map;
    TrajEntry *traj;
    size_t traj_n, traj_cap;
    int lost_streak;
    int n_scans;
    unsigned char *cov;     /* which motor-angle bins have been seen (init_bins entries) */
    int cov_count;
    Target target;
    int since_target;
    int slam_enabled;       /* 1 = track motion (mobile); 0 = fixed: pose frozen, scans just added to the map */
} Mapper;

void mapper_init(Mapper *m, const MapperConfig *cfg);
void mapper_free(Mapper *m);

/* Switch between mobile mapping (SLAM on: scan matching moves the pose) and fixed mapping
 * (SLAM off: the pose is frozen, so the scanner must not move). Takes effect from the next
 * scan, and can be changed at any time without losing the map. Switching back on resumes
 * tracking from the frozen pose with zero velocity. */
void mapper_set_slam(Mapper *m, int on);

/* Fraction of the start-up motor sweep covered (0..1), and whether start-up is finished. */
double mapper_init_coverage(const Mapper *m);
int mapper_initialized(const Mapper *m);

/* Process one scan. `imu` may be NULL (LiDAR only). Fills *out. */
void mapper_process(Mapper *m, const Scan *scan, const ImuOrientation *imu, PoseEstimate *out);

/* Append the map's points (voxel centroids) to *out. */
void mapper_map_points(const Mapper *m, PointCloud *out);

#endif
