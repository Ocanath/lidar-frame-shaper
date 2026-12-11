/*
 * icp.h - point-to-plane ICP with soft priors on the predicted pose.
 *
 * Why not plain ICP: this scanner spins a vertical-plane fan slowly about the motor axis, so a
 * single scan (and an early map) constrains only some directions; plain ICP slides freely along
 * the rest. Here the IMU-predicted rotation and the constant-velocity translation enter the
 * least-squares problem as Gaussian priors:
 *
 *     minimise   sum_i huber( n_i . (R p_i + t - q_i) )^2 / sigma_d^2
 *              + |log(R_pred^T R)|^2 / sigma_r^2  +  |t - t_pred|^2 / sigma_t^2
 *
 * Directions the LiDAR data pin down are decided by the data (its information is orders of
 * magnitude larger than the priors'); directions it cannot see stay at the prediction.
 */
#ifndef ICP_H
#define ICP_H

#include "kdtree.h"
#include "pointcloud.h"
#include "slam_math.h"

#define ICP_MAX_STAGES 4

typedef struct {
    double corr_schedule[ICP_MAX_STAGES]; /* max correspondence distance per stage (m) */
    int n_stages;
    int iters_per_stage;
    double sigma_d;     /* point-to-plane noise (m) */
    double sigma_r;     /* trust in the IMU rotation (rad) */
    double sigma_t;     /* trust in the constant-velocity translation (m) */
    double huber_k;     /* residual (m) beyond which weights fall off as 1/|r| */
} IcpParams;

void icp_params_default(IcpParams *p);

/* The thing we register against: map points, a surface normal for each, and a k-d tree. */
typedef struct {
    PointCloud pts;
    Vec3 *normals;
    KdTree tree;
    int valid;
} Target;

void target_init(Target *t);
void target_free(Target *t);
/* Takes OWNERSHIP of the points in *cloud (it is left empty), estimates a normal for every
 * point from its neighbours within `normal_radius` (at most `max_nn`), and builds the tree. */
void target_build(Target *t, PointCloud *cloud, double normal_radius, int max_nn);

typedef struct {
    Pose T;
    size_t n_inliers;
    double fraction;    /* inliers / source points, at the final (tightest) correspondence distance */
    double rmse;        /* RMS point-to-plane residual of the inliers (m) */
} IcpResult;

/* Align `src` (n points in the scan's own frame) to the target, starting from T_pred. */
IcpResult icp_register(const Vec3 *src, size_t n_src, const Target *tgt, Pose T_pred, const IcpParams *prm);

#endif
