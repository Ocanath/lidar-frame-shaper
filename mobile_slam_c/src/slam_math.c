#include "slam_math.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- memory ---------------------------------------------------------------------------- */
static void *check_alloc(void *p, size_t bytes) {
    if (!p && bytes) {
        fprintf(stderr, "fatal: out of memory (asked for %zu bytes)\n", bytes);
        abort();
    }
    return p;
}
void *xmalloc(size_t bytes) { return check_alloc(malloc(bytes ? bytes : 1), bytes); }
void *xcalloc(size_t count, size_t size) { return check_alloc(calloc(count ? count : 1, size ? size : 1), count * size); }
void *xrealloc(void *ptr, size_t bytes) { return check_alloc(realloc(ptr, bytes ? bytes : 1), bytes); }

/* ---- Mat3 ------------------------------------------------------------------------------ */
Mat3 mat3_identity(void) {
    Mat3 r = {{1, 0, 0, 0, 1, 0, 0, 0, 1}};
    return r;
}

Mat3 mat3_mul(Mat3 a, Mat3 b) {
    Mat3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[3 * i + j] = a.m[3 * i] * b.m[j] + a.m[3 * i + 1] * b.m[3 + j] + a.m[3 * i + 2] * b.m[6 + j];
    return r;
}

Mat3 mat3_transpose(Mat3 a) {
    Mat3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r.m[3 * i + j] = a.m[3 * j + i];
    return r;
}

Mat3 mat3_rot_x(double a) {
    double c = cos(a), s = sin(a);
    Mat3 r = {{1, 0, 0, 0, c, -s, 0, s, c}};
    return r;
}
Mat3 mat3_rot_y(double a) {
    double c = cos(a), s = sin(a);
    Mat3 r = {{c, 0, s, 0, 1, 0, -s, 0, c}};
    return r;
}
Mat3 mat3_rot_z(double a) {
    double c = cos(a), s = sin(a);
    Mat3 r = {{c, -s, 0, s, c, 0, 0, 0, 1}};
    return r;
}

Mat3 mat3_from_rotvec(Vec3 rv) {
    double th2 = v3_dot(rv, rv), th = sqrt(th2);
    double a, b; /* R = I + a*[rv]x + b*[rv]x^2 */
    if (th < 1e-4) {
        a = 1.0 - th2 / 6.0;
        b = 0.5 - th2 / 24.0;
    } else {
        a = sin(th) / th;
        b = (1.0 - cos(th)) / th2;
    }
    Mat3 K = {{0, -rv.z, rv.y, rv.z, 0, -rv.x, -rv.y, rv.x, 0}}; /* cross-product matrix */
    Mat3 K2 = mat3_mul(K, K);
    Mat3 R = mat3_identity();
    for (int i = 0; i < 9; i++) R.m[i] += a * K.m[i] + b * K2.m[i];
    return R;
}

Vec3 mat3_to_rotvec(Mat3 R) { return quat_to_rotvec(quat_from_mat3(R)); }

/* ---- Quat ------------------------------------------------------------------------------ */
Quat quat_identity(void) {
    Quat q = {0, 0, 0, 1};
    return q;
}

Quat quat_mul(Quat a, Quat b) {
    Quat r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}

Quat quat_conj(Quat q) {
    Quat r = {-q.x, -q.y, -q.z, q.w};
    return r;
}

Quat quat_normalize(Quat q) {
    double n = sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n < 1e-300) return quat_identity();
    Quat r = {q.x / n, q.y / n, q.z / n, q.w / n};
    return r;
}

Vec3 quat_rotate(Quat q, Vec3 v) {
    /* v' = v + 2w(u x v) + 2 u x (u x v),  u = vector part of q */
    Vec3 u = v3(q.x, q.y, q.z);
    Vec3 uv = v3_cross(u, v);
    Vec3 uuv = v3_cross(u, uv);
    return v3_add(v, v3_scale(v3_add(v3_scale(uv, q.w), uuv), 2.0));
}

Quat quat_from_rotvec(Vec3 rv) {
    double th = v3_norm(rv);
    double k = (th < 1e-8) ? 0.5 - th * th / 48.0 : sin(th / 2.0) / th;
    Quat q = {rv.x * k, rv.y * k, rv.z * k, cos(th / 2.0)};
    return q;
}

Vec3 quat_to_rotvec(Quat q) {
    if (q.w < 0) { q.x = -q.x; q.y = -q.y; q.z = -q.z; q.w = -q.w; } /* take the short way round */
    double s = sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (s < 1e-12) return v3(2.0 * q.x, 2.0 * q.y, 2.0 * q.z);
    double k = 2.0 * atan2(s, q.w) / s;
    return v3(q.x * k, q.y * k, q.z * k);
}

Quat quat_from_mat3(Mat3 R) {
    const double *m = R.m;
    double tr = m[0] + m[4] + m[8];
    Quat q;
    if (tr > 0) {
        double s = sqrt(tr + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (m[7] - m[5]) / s;
        q.y = (m[2] - m[6]) / s;
        q.z = (m[3] - m[1]) / s;
    } else if (m[0] > m[4] && m[0] > m[8]) {
        double s = sqrt(1.0 + m[0] - m[4] - m[8]) * 2.0;
        q.w = (m[7] - m[5]) / s;
        q.x = 0.25 * s;
        q.y = (m[1] + m[3]) / s;
        q.z = (m[2] + m[6]) / s;
    } else if (m[4] > m[8]) {
        double s = sqrt(1.0 + m[4] - m[0] - m[8]) * 2.0;
        q.w = (m[2] - m[6]) / s;
        q.x = (m[1] + m[3]) / s;
        q.y = 0.25 * s;
        q.z = (m[5] + m[7]) / s;
    } else {
        double s = sqrt(1.0 + m[8] - m[0] - m[4]) * 2.0;
        q.w = (m[3] - m[1]) / s;
        q.x = (m[2] + m[6]) / s;
        q.y = (m[5] + m[7]) / s;
        q.z = 0.25 * s;
    }
    return quat_normalize(q);
}

Mat3 quat_to_mat3(Quat q) {
    double x = q.x, y = q.y, z = q.z, w = q.w;
    Mat3 R = {{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
               2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
               2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
    return R;
}

Quat quat_slerp(Quat a, Quat b, double t) {
    double d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (d < 0) { b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w; d = -d; } /* shortest arc */
    double wa, wb;
    if (d > 0.9995) { /* nearly identical: plain linear blend is accurate and avoids 0/0 */
        wa = 1.0 - t;
        wb = t;
    } else {
        double th = acos(d), s = sin(th);
        wa = sin((1.0 - t) * th) / s;
        wb = sin(t * th) / s;
    }
    Quat r = {wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z, wa * a.w + wb * b.w};
    return quat_normalize(r);
}

double quat_angle(Quat q) {
    double s = sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    return 2.0 * atan2(s, fabs(q.w));
}

Quat quat_from_euler_xyz(double roll, double pitch, double yaw) {
    Quat qx = {sin(roll / 2), 0, 0, cos(roll / 2)};
    Quat qy = {0, sin(pitch / 2), 0, cos(pitch / 2)};
    Quat qz = {0, 0, sin(yaw / 2), cos(yaw / 2)};
    return quat_mul(qz, quat_mul(qy, qx));
}

Quat quat_taking(Vec3 u, Vec3 v) {
    Vec3 axis = v3_cross(u, v);
    double s = v3_norm(axis), c = v3_dot(u, v);
    if (s < 1e-9) {
        if (c > 0) return quat_identity(); /* already pointing the same way */
        Vec3 perp = v3_cross(u, v3(1, 0, 0)); /* exactly opposite: any perpendicular axis works */
        if (v3_norm(perp) < 1e-6) perp = v3_cross(u, v3(0, 1, 0));
        return quat_from_rotvec(v3_scale(perp, SLAM_PI / v3_norm(perp)));
    }
    return quat_from_rotvec(v3_scale(axis, atan2(s, c) / s));
}

/* ---- Pose ------------------------------------------------------------------------------ */
Pose pose_identity(void) {
    Pose T;
    T.R = mat3_identity();
    T.t = v3(0, 0, 0);
    return T;
}

/* ---- linear algebra -------------------------------------------------------------------- */
int lin_solve(double *A, double *b, int n) {
    for (int col = 0; col < n; col++) {
        int piv = col; /* pick the largest entry in this column as the pivot (numerical safety) */
        for (int r = col + 1; r < n; r++)
            if (fabs(A[r * n + col]) > fabs(A[piv * n + col])) piv = r;
        if (fabs(A[piv * n + col]) < 1e-300) return 0;
        if (piv != col) {
            for (int c = 0; c < n; c++) {
                double tmp = A[col * n + c];
                A[col * n + c] = A[piv * n + c];
                A[piv * n + c] = tmp;
            }
            double tb = b[col]; b[col] = b[piv]; b[piv] = tb;
        }
        for (int r = col + 1; r < n; r++) { /* eliminate below the pivot */
            double f = A[r * n + col] / A[col * n + col];
            if (f == 0.0) continue;
            for (int c = col; c < n; c++) A[r * n + c] -= f * A[col * n + c];
            b[r] -= f * b[col];
        }
    }
    for (int r = n - 1; r >= 0; r--) { /* back-substitution */
        double s = b[r];
        for (int c = r + 1; c < n; c++) s -= A[r * n + c] * b[c];
        b[r] = s / A[r * n + r];
    }
    return 1;
}

void sym3_eigen(const Mat3 *S, double evals[3], Mat3 *evecs) {
    double a[3][3], v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) a[i][j] = S->m[3 * i + j];

    static const int pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
    for (int sweep = 0; sweep < 32; sweep++) {
        double off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        double diag = a[0][0] * a[0][0] + a[1][1] * a[1][1] + a[2][2] * a[2][2];
        if (off <= 1e-30 * (diag + off) || off == 0.0) break;
        for (int k = 0; k < 3; k++) {
            int p = pairs[k][0], q = pairs[k][1];
            if (a[p][q] == 0.0) continue;
            double theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            double t = (theta >= 0 ? 1.0 : -1.0) / (fabs(theta) + sqrt(theta * theta + 1.0));
            double c = 1.0 / sqrt(t * t + 1.0), s = t * c;
            double apq = a[p][q];
            a[p][p] -= t * apq;
            a[q][q] += t * apq;
            a[p][q] = a[q][p] = 0.0;
            for (int r = 0; r < 3; r++) {
                if (r != p && r != q) {
                    double arp = a[r][p], arq = a[r][q];
                    a[r][p] = a[p][r] = c * arp - s * arq;
                    a[r][q] = a[q][r] = s * arp + c * arq;
                }
                double vrp = v[r][p], vrq = v[r][q];
                v[r][p] = c * vrp - s * vrq;
                v[r][q] = s * vrp + c * vrq;
            }
        }
    }

    int order[3] = {0, 1, 2}; /* sort eigenvalues ascending (3 elements: a tiny bubble sort) */
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2 - i; j++)
            if (a[order[j]][order[j]] > a[order[j + 1]][order[j + 1]]) {
                int tmp = order[j]; order[j] = order[j + 1]; order[j + 1] = tmp;
            }
    for (int k = 0; k < 3; k++) {
        evals[k] = a[order[k]][order[k]];
        for (int r = 0; r < 3; r++) evecs->m[3 * r + k] = v[r][order[k]];
    }
}
