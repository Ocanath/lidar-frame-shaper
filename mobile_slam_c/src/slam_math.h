/*
 * slam_math.h - the small maths toolbox the rest of the program is built on.
 *
 * In the Python version numpy and scipy supplied all of this. In C we write the (few) pieces
 * we need: 3-vectors, 3x3 rotation matrices, unit quaternions, rigid-body poses, a tiny
 * linear solver and a 3x3 symmetric eigen-solver. The one-line functions are `static inline`
 * so the compiler can paste them straight into the hot loops (ICP calls them millions of
 * times per scan).
 *
 * Conventions
 *   * Everything is double precision.
 *   * Mat3 is row-major: element (row r, column c) is m[3*r + c].
 *   * Quat stores (x, y, z, w) - scalar part LAST, the same order scipy uses.
 *   * Pose {R, t} maps a point p to  R*p + t.
 */
#ifndef SLAM_MATH_H
#define SLAM_MATH_H

#include <math.h>
#include <stddef.h>
#include <stdlib.h> /* free() - every module that uses xmalloc() needs it */

#define SLAM_PI 3.14159265358979323846
#define DEG2RAD(d) ((d) * (SLAM_PI / 180.0))
#define RAD2DEG(r) ((r) * (180.0 / SLAM_PI))

typedef struct { double x, y, z; } Vec3;
typedef struct { double m[9]; } Mat3;
typedef struct { double x, y, z, w; } Quat;
typedef struct { Mat3 R; Vec3 t; } Pose;

/* ---- memory: allocate or die ---------------------------------------------------------- */
/* On a Pi with gigabytes of RAM, running out of memory means something is badly wrong, so
 * these helpers print a message and abort() instead of forcing every caller to check. */
void *xmalloc(size_t bytes);
void *xcalloc(size_t count, size_t size);
void *xrealloc(void *ptr, size_t bytes);

/* ---- Vec3 ------------------------------------------------------------------------------ */
static inline Vec3 v3(double x, double y, double z) { Vec3 r = {x, y, z}; return r; }
static inline Vec3 v3_add(Vec3 a, Vec3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline Vec3 v3_scale(Vec3 a, double s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline double v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 v3_cross(Vec3 a, Vec3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline double v3_norm(Vec3 a) { return sqrt(v3_dot(a, a)); }

/* ---- Mat3 ------------------------------------------------------------------------------ */
Mat3 mat3_identity(void);
Mat3 mat3_mul(Mat3 a, Mat3 b);        /* a * b */
Mat3 mat3_transpose(Mat3 a);
Mat3 mat3_rot_x(double angle);
Mat3 mat3_rot_y(double angle);
Mat3 mat3_rot_z(double angle);
Mat3 mat3_from_rotvec(Vec3 rv);       /* Rodrigues' formula: axis * angle -> matrix */
Vec3 mat3_to_rotvec(Mat3 R);          /* the inverse (the "log map") */

static inline Vec3 mat3_apply(const Mat3 *M, Vec3 v) {          /* M * v */
    return v3(M->m[0] * v.x + M->m[1] * v.y + M->m[2] * v.z,
              M->m[3] * v.x + M->m[4] * v.y + M->m[5] * v.z,
              M->m[6] * v.x + M->m[7] * v.y + M->m[8] * v.z);
}
static inline Vec3 mat3_apply_t(const Mat3 *M, Vec3 v) {        /* M^T * v (= M^-1 * v for a rotation) */
    return v3(M->m[0] * v.x + M->m[3] * v.y + M->m[6] * v.z,
              M->m[1] * v.x + M->m[4] * v.y + M->m[7] * v.z,
              M->m[2] * v.x + M->m[5] * v.y + M->m[8] * v.z);
}

/* ---- Quat ------------------------------------------------------------------------------ */
Quat quat_identity(void);
Quat quat_mul(Quat a, Quat b);        /* a * b: apply b first, then a */
Quat quat_conj(Quat q);               /* the inverse of a unit quaternion */
Quat quat_normalize(Quat q);
Vec3 quat_rotate(Quat q, Vec3 v);
Quat quat_from_rotvec(Vec3 rv);
Vec3 quat_to_rotvec(Quat q);
Quat quat_from_mat3(Mat3 R);
Mat3 quat_to_mat3(Quat q);
Quat quat_slerp(Quat a, Quat b, double t);   /* spherical linear interpolation, t in [0,1] */
double quat_angle(Quat q);                   /* rotation angle in [0, pi], radians */
Quat quat_from_euler_xyz(double roll, double pitch, double yaw);  /* extrinsic x, y, z = Rz*Ry*Rx */
Quat quat_taking(Vec3 u, Vec3 v);            /* smallest rotation turning unit vector u into v */

/* ---- Pose ------------------------------------------------------------------------------ */
Pose pose_identity(void);
static inline Vec3 pose_apply(const Pose *T, Vec3 p) { return v3_add(mat3_apply(&T->R, p), T->t); }

/* ---- small linear algebra -------------------------------------------------------------- */
/* Solve A x = b for an n x n system (n <= 8) by Gaussian elimination with partial pivoting.
 * A (row-major) and b are overwritten; the solution is left in b. Returns 0 if singular. */
int lin_solve(double *A, double *b, int n);

/* Eigen-decomposition of a symmetric 3x3 matrix (Jacobi rotations). evals[] is ascending;
 * column k of evecs is the unit eigenvector for evals[k]. */
void sym3_eigen(const Mat3 *S, double evals[3], Mat3 *evecs);

#endif
