/*
 * Unit and end-to-end tests. Build and run with:   make test      (or: cmake --build . && ctest)
 *
 * No test framework: CHECK() counts a failure and keeps going, and each test is a plain
 * function. The program's exit code is the number of failed checks (0 = all good).
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#ifdef _WIN32
#include <direct.h>
#define RMDIR _rmdir
#else
#include <unistd.h>
#define RMDIR rmdir
#endif

#include "buttons.h"
#include "icp.h"
#include "imu.h"
#include "kdtree.h"
#include "laz.h"
#include "mapper.h"
#include "output.h"
#include "packets.h"
#include "pipeline.h"
#include "platform.h"
#include "pointcloud.h"
#include "recording.h"
#include "sim.h"
#include "slam_math.h"
#include "timesync.h"

static int g_checks = 0, g_failed = 0;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        g_checks++;                                                                    \
        if (!(cond)) { g_failed++; printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                          \
    do {                                                                               \
        double _a = (a), _b = (b), _t = (tol);                                         \
        g_checks++;                                                                    \
        if (!(fabs(_a - _b) <= _t)) {                                                  \
            g_failed++;                                                                \
            printf("    FAIL %s:%d: %s = %.9g, expected %.9g (+/- %g)\n", __FILE__, __LINE__, #a, _a, _b, _t); \
        }                                                                              \
    } while (0)

#define RUN(fn)                                                                        \
    do {                                                                               \
        int before = g_failed;                                                         \
        fn();                                                                          \
        printf("  %-44s %s\n", #fn, g_failed == before ? "ok" : "FAILED");             \
    } while (0)

/* ---- helpers --------------------------------------------------------------------------------- */
static void put_u16(uint8_t *p, unsigned v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_f32(uint8_t *p, float f) { uint32_t b; memcpy(&b, &f, 4); put_u32(p, b); }

/* A packet whose only return is block 0, channel 0 (laser 0 = -15 deg). */
static void one_return_packet(uint8_t *buf, unsigned dist_raw, unsigned az_cdeg, int32_t motor_q14, uint32_t ts) {
    memset(buf, 0, LIDAR_PACKET_LEN);
    for (int b = 0; b < 12; b++) {
        uint8_t *o = buf + b * 103;
        o[0] = 0xFF;
        o[1] = 0xEE;
        put_u16(o + 2, az_cdeg);
        uint32_t m = (uint32_t)motor_q14 & 0xFFFFFF;
        o[4] = (uint8_t)m; o[5] = (uint8_t)(m >> 8); o[6] = (uint8_t)(m >> 16);
    }
    put_u16(buf + 7, dist_raw);
    put_u32(buf + 1236, ts);
}

static double yaw_deg(Mat3 R) { return RAD2DEG(atan2(R.m[3], R.m[0])); }

/* ---- packets --------------------------------------------------------------------------------- */
static void test_lidar_point_geometry(void) {
    uint8_t buf[LIDAR_PACKET_LEN];
    static LidarPacket pkt;
    one_return_packet(buf, 5000, 9000, 16384, 123456);
    CHECK(decode_lidar_packet(buf, sizeof buf, 0.002, &pkt));
    CHECK(pkt.n == 1);
    CHECK(pkt.ts_us == 123456);
    double el = DEG2RAD(-15.0);
    CHECK_NEAR(pkt.pts[0].x, 10 * cos(el), 1e-9);
    CHECK_NEAR(pkt.pts[0].y, 0.0, 1e-9);
    CHECK_NEAR(pkt.pts[0].z, 10 * sin(el), 1e-9);
    CHECK_NEAR(pkt.motor_rad[0], 1.0, 1e-9);
    CHECK(pkt.t_off_s[0] == 0.0);
}

static void test_motor_angle_sign_extension(void) {
    uint8_t buf[LIDAR_PACKET_LEN];
    static LidarPacket pkt;
    one_return_packet(buf, 5000, 9000, -8192, 0);
    CHECK(decode_lidar_packet(buf, sizeof buf, 0.002, &pkt));
    CHECK_NEAR(pkt.motor_rad[0], -0.5, 1e-9);
}

static void test_lidar_to_base(void) {
    Vec3 p = v3(1, 2, 3), out;
    double m0 = 0.0, m90 = SLAM_PI / 2;
    /* mount maps lidar (x, y, z) -> base (z, x, y); then spin about z by the motor angle */
    lidar_to_base(&p, &m0, 1, 0.0, &out);
    CHECK_NEAR(out.x, 3, 1e-12); CHECK_NEAR(out.y, 1, 1e-12); CHECK_NEAR(out.z, 2, 1e-12);
    lidar_to_base(&p, &m90, 1, 0.0, &out);
    CHECK_NEAR(out.x, -1, 1e-12); CHECK_NEAR(out.y, 3, 1e-12); CHECK_NEAR(out.z, 2, 1e-12);
}

static void test_bad_packets_rejected(void) {
    static LidarPacket pkt;
    ImuSample s;
    uint8_t junk[100] = {0}, zeros[LIDAR_PACKET_LEN] = {0};
    CHECK(!decode_lidar_packet(junk, sizeof junk, 0.002, &pkt));   /* wrong length */
    CHECK(!decode_lidar_packet(zeros, sizeof zeros, 0.002, &pkt)); /* no 0xFFEE block headers */
    CHECK(!decode_imu_packet(junk, 5, &s));
}

static void test_imu_packet(void) {
    uint8_t buf[IMU_PACKET_LEN];
    memset(buf, 0, sizeof buf);
    put_u32(buf, 7);
    put_u32(buf + 4, 1000000);
    float v[6] = {1, 2, 3, 4, 5, 6};
    for (int i = 0; i < 6; i++) put_f32(buf + 12 + 4 * i, v[i]);
    ImuSample s;
    CHECK(decode_imu_packet(buf, sizeof buf, &s));
    CHECK(s.seq == 7 && s.t_us == 1000000);
    CHECK_NEAR(s.accel.x, 1, 0); CHECK_NEAR(s.accel.y, 2, 0); CHECK_NEAR(s.accel.z, 3, 0);
    CHECK_NEAR(s.gyro_dps.x, 4, 0); CHECK_NEAR(s.gyro_dps.y, 5, 0); CHECK_NEAR(s.gyro_dps.z, 6, 0);
}

/* ---- clock sync ------------------------------------------------------------------------------ */
static void test_hour_wrap_is_continuous(void) {
    ClockSync cs;
    clocksync_init(&cs, 3600000000LL, 2e-4);
    double prev = 0;
    for (int k = -5; k <= 5; k++) { /* lidar timestamps straddling the top of the hour */
        uint64_t remote = (uint64_t)((int64_t)((3600.0 + k * 0.1) * 1e6) % 3600000000LL);
        double t = clocksync_to_local(&cs, remote, 1000.0 + k * 0.1);
        if (k > -5) CHECK_NEAR(t - prev, 0.1, 1e-6);
        prev = t;
    }
}

static void test_tracks_least_delayed_packet(void) {
    ClockSync cs;
    clocksync_init(&cs, 0, 2e-4);
    const double delays[4] = {0.005, 0.001, 0.009, 0.004};
    double out[4];
    for (int i = 0; i < 4; i++) out[i] = clocksync_to_local(&cs, (uint64_t)(i * 1e4), 50.0 + i * 0.01 + delays[i]);
    CHECK_NEAR(out[3] - 50.0 - 3 * 0.01, 0.001, 2e-4);
}

/* ---- IMU filter ------------------------------------------------------------------------------ */
static void still(ImuOrientation *imu, int n, Vec3 accel) {
    for (int i = 0; i < n; i++) imu_add_sample(imu, i * 0.01, accel, v3(0, 0, 0));
}

static void test_gravity_pulls_tilt_to_truth(void) {
    ImuOrientation imu;
    imu_init(&imu, quat_identity());
    still(&imu, 100, v3(0, 0, GRAVITY));
    CHECK(imu.ready);
    double tilt = DEG2RAD(20.0);
    Vec3 a = v3(0, GRAVITY * sin(tilt), GRAVITY * cos(tilt));
    for (int i = 100; i < 800; i++) imu_add_sample(&imu, i * 0.01, a, v3(0, 0, 0));
    Vec3 up_body = quat_rotate(quat_conj(imu.rot), v3(0, 0, 1));
    CHECK_NEAR(up_body.x, a.x / GRAVITY, 0.02);
    CHECK_NEAR(up_body.y, a.y / GRAVITY, 0.02);
    CHECK_NEAR(up_body.z, a.z / GRAVITY, 0.02);
    imu_free(&imu);
}

static void test_gyro_integration_and_bias(void) {
    ImuOrientation imu;
    imu_init(&imu, quat_identity());
    for (int i = 0; i < 100; i++) imu_add_sample(&imu, i * 0.01, v3(0, 0, GRAVITY), v3(0.5, 0, 0)); /* still, 0.5 deg/s bias */
    CHECK_NEAR(RAD2DEG(imu.bias.x), 0.5, 1e-6);
    CHECK_NEAR(RAD2DEG(imu.bias.y), 0.0, 1e-6);
    for (int i = 100; i < 300; i++) imu_add_sample(&imu, i * 0.01, v3(0, 0, GRAVITY), v3(0.5, 0, 30.0)); /* 30 deg/s yaw for 2 s */
    CHECK_NEAR(yaw_deg(quat_to_mat3(imu.rot)), 60.0, 1.0);
    imu_free(&imu);
}

static void test_interpolation_between_samples(void) {
    ImuOrientation imu;
    imu_init(&imu, quat_identity());
    still(&imu, 100, v3(0, 0, GRAVITY));
    for (int i = 100; i < 200; i++) imu_add_sample(&imu, i * 0.01, v3(0, 0, GRAVITY), v3(0, 0, 90.0));
    Quat a = imu_rotation_at(&imu, 1.50), b = imu_rotation_at(&imu, 1.55);
    CHECK_NEAR(RAD2DEG(quat_angle(quat_mul(quat_conj(a), b))), 4.5, 0.1);
    imu_free(&imu);
}

/* ---- the maths toolbox (these replaced scipy/numpy calls) ------------------------------------ */
static void test_rotation_conversions(void) {
    Vec3 rv = v3(0.3, -0.5, 0.7);
    Quat q = quat_from_rotvec(rv);
    Vec3 back = quat_to_rotvec(q);
    CHECK_NEAR(back.x, rv.x, 1e-12); CHECK_NEAR(back.y, rv.y, 1e-12); CHECK_NEAR(back.z, rv.z, 1e-12);

    Mat3 R = mat3_from_rotvec(rv), Rq = quat_to_mat3(q);   /* Rodrigues and quaternion agree */
    for (int i = 0; i < 9; i++) CHECK_NEAR(R.m[i], Rq.m[i], 1e-12);
    Vec3 rb = mat3_to_rotvec(R);                           /* matrix -> rotation vector */
    CHECK_NEAR(rb.x, rv.x, 1e-12); CHECK_NEAR(rb.y, rv.y, 1e-12); CHECK_NEAR(rb.z, rv.z, 1e-12);

    Vec3 p = v3(1, 2, 3), a = quat_rotate(q, p), b = mat3_apply(&R, p);   /* rotating a vector */
    CHECK_NEAR(a.x, b.x, 1e-12); CHECK_NEAR(a.y, b.y, 1e-12); CHECK_NEAR(a.z, b.z, 1e-12);

    Mat3 big = mat3_from_rotvec(v3(0, 0, SLAM_PI - 1e-6));  /* near 180 degrees */
    CHECK_NEAR(v3_norm(mat3_to_rotvec(big)), SLAM_PI - 1e-6, 1e-9);
    Vec3 tiny = mat3_to_rotvec(mat3_from_rotvec(v3(1e-9, 0, 0)));  /* near zero */
    CHECK_NEAR(tiny.x, 1e-9, 1e-15);

    Quat qm = quat_from_mat3(mat3_rot_z(2.0));              /* all four branches of the matrix->quaternion code */
    CHECK_NEAR(quat_angle(qm), 2.0, 1e-12);
    for (int axis = 0; axis < 3; axis++) {
        Mat3 M = axis == 0 ? mat3_rot_x(3.0) : (axis == 1 ? mat3_rot_y(3.0) : mat3_rot_z(3.0));
        CHECK_NEAR(quat_angle(quat_from_mat3(M)), 3.0, 1e-12);
    }
    /* extrinsic xyz Euler == Rz(yaw) Ry(pitch) Rx(roll) */
    Mat3 E = quat_to_mat3(quat_from_euler_xyz(0.1, 0.2, 0.3));
    Mat3 M = mat3_mul(mat3_rot_z(0.3), mat3_mul(mat3_rot_y(0.2), mat3_rot_x(0.1)));
    for (int i = 0; i < 9; i++) CHECK_NEAR(E.m[i], M.m[i], 1e-12);
}

static void test_slerp_and_taking(void) {
    Quat a = quat_from_rotvec(v3(0, 0, 0.2)), b = quat_from_rotvec(v3(0, 0, 1.0));
    Vec3 mid = quat_to_rotvec(quat_slerp(a, b, 0.5));
    CHECK_NEAR(mid.z, 0.6, 1e-12);
    Vec3 mid2 = quat_to_rotvec(quat_slerp(a, quat_from_rotvec(v3(0, 0, 0.2000001)), 0.5)); /* nearly identical branch */
    CHECK_NEAR(mid2.z, 0.20000005, 1e-9);

    Vec3 u = v3_scale(v3(1, 2, 2), 1.0 / 3.0), v = v3(0, 0, 1);
    Vec3 r = quat_rotate(quat_taking(u, v), u);
    CHECK_NEAR(r.x, 0, 1e-12); CHECK_NEAR(r.y, 0, 1e-12); CHECK_NEAR(r.z, 1, 1e-12);
    Vec3 w = quat_rotate(quat_taking(v3(0, 0, -1), v), v3(0, 0, -1));   /* exactly opposite */
    CHECK_NEAR(w.z, 1, 1e-12);
}

static void test_linear_algebra(void) {
    double A[9] = {0, 2, 1, 1, 0, 3, 4, 1, 0}, b[3] = {5, 10, 5}; /* A * (1,1,3) */ /* needs a row swap (zero pivot) */
    CHECK(lin_solve(A, b, 3));
    CHECK_NEAR(b[0], 1, 1e-12); CHECK_NEAR(b[1], 1, 1e-12); CHECK_NEAR(b[2], 3, 1e-12);

    double S[4] = {1, 2, 2, 4}, c[2] = {1, 1};   /* singular */
    CHECK(!lin_solve(S, c, 2));

    /* symmetric 3x3 eigen-solver on a matrix with known eigenvalues 1, 2, 4 about a rotated frame */
    Mat3 Q = mat3_from_rotvec(v3(0.4, 0.2, -0.3));
    Mat3 D = {{1, 0, 0, 0, 2, 0, 0, 0, 4}};
    Mat3 S3 = mat3_mul(Q, mat3_mul(D, mat3_transpose(Q)));
    double ev[3];
    Mat3 V;
    sym3_eigen(&S3, ev, &V);
    CHECK_NEAR(ev[0], 1, 1e-12); CHECK_NEAR(ev[1], 2, 1e-12); CHECK_NEAR(ev[2], 4, 1e-12);
    Vec3 e0 = v3(V.m[0], V.m[3], V.m[6]);                    /* eigenvector of the smallest eigenvalue... */
    Vec3 q0 = v3(Q.m[0], Q.m[3], Q.m[6]);                    /* ...is the first column of Q (up to sign) */
    CHECK_NEAR(fabs(v3_dot(e0, q0)), 1.0, 1e-12);
}

/* ---- data structures ------------------------------------------------------------------------- */
static uint64_t g_seed = 12345;
static double frand(void) { /* deterministic pseudo-random in [0,1) */
    g_seed ^= g_seed >> 12; g_seed ^= g_seed << 25; g_seed ^= g_seed >> 27;
    return (double)((g_seed * 0x2545F4914F6CDD1DULL) >> 11) / 9007199254740992.0;
}

static void test_voxel_grid(void) {
    VoxelGrid g;
    voxelgrid_init(&g, 0.1);
    voxelgrid_add(&g, v3(0.01, 0.01, 0.01));
    voxelgrid_add(&g, v3(0.03, 0.05, 0.07));   /* same cube: averaged */
    voxelgrid_add(&g, v3(-0.01, 0.01, 0.01));  /* neighbouring cube (negative x) */
    CHECK(g.used == 2);
    PointCloud pc;
    pc_init(&pc);
    voxelgrid_to_cloud(&g, &pc);
    CHECK(pc.n == 2);
    int found_avg = 0;
    for (size_t i = 0; i < pc.n; i++)
        if (fabs(pc.p[i].x - 0.02) < 1e-12 && fabs(pc.p[i].y - 0.03) < 1e-12 && fabs(pc.p[i].z - 0.04) < 1e-12) found_avg = 1;
    CHECK(found_avg);
    pc_free(&pc);

    /* growth: 50,000 distinct cubes force several rehashes, and nothing may be lost */
    VoxelGrid big;
    voxelgrid_init(&big, 1.0);
    for (int i = 0; i < 50000; i++) voxelgrid_add(&big, v3(i % 100 + 0.5, (i / 100) % 100 + 0.5, i / 10000 + 0.5));
    CHECK(big.used == 50000);
    voxelgrid_free(&big);
    voxelgrid_free(&g);
}

static void test_kdtree_matches_brute_force(void) {
    enum { N = 3000, Q = 300, K = 12 };
    static Vec3 pts[N];
    for (int i = 0; i < N; i++) {
        pts[i] = v3(frand() * 10, frand() * 8, frand() * 3);
        if (i % 7 == 0) pts[i].x = 5.0; /* plenty of equal coordinates, like real walls */
    }
    KdTree t;
    kd_build(&t, pts, N);
    int nn_bad = 0, knn_bad = 0;
    for (int qi = 0; qi < Q; qi++) {
        Vec3 q = v3(frand() * 10, frand() * 8, frand() * 3);
        double best = 1e300;
        int bi = -1;
        for (int i = 0; i < N; i++) {
            double d2 = v3_dot(v3_sub(pts[i], q), v3_sub(pts[i], q));
            if (d2 < best) { best = d2; bi = i; }
        }
        double d2k;
        int got = kd_nearest(&t, q, 1e9, &d2k);
        if (got < 0 || fabs(d2k - best) > 1e-12) nn_bad++;
        (void)bi;
        double lim = sqrt(best) * 0.999;                       /* nothing closer than the true nearest: must report none */
        if (kd_nearest(&t, q, lim, &d2k) != -1) nn_bad++;

        /* k nearest within a radius, against a brute-force sort */
        double radius = 1.0;
        double all[N];
        int na = 0;
        for (int i = 0; i < N; i++) {
            double d2 = v3_dot(v3_sub(pts[i], q), v3_sub(pts[i], q));
            if (d2 < radius * radius) all[na++] = d2;
        }
        for (int i = 1; i < na; i++) { double x = all[i]; int j = i - 1; while (j >= 0 && all[j] > x) { all[j + 1] = all[j]; j--; } all[j + 1] = x; }
        int idx[K];
        double d2[K];
        int cnt = kd_knn_radius(&t, q, radius, K, idx, d2);
        int expect = na < K ? na : K;
        if (cnt != expect) knn_bad++;
        for (int i = 0; i < cnt && i < expect; i++) if (fabs(d2[i] - all[i]) > 1e-12) knn_bad++;
    }
    CHECK(nn_bad == 0);
    CHECK(knn_bad == 0);
    kd_free(&t);
}

static void test_scan_assembler(void) {
    ScanAssembler a;
    scan_assembler_init(&a, 0.5);
    Vec3 p[4] = {{1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}};
    double m[4] = {0, 0, 0, 0}, t1[4] = {10.0, 10.1, 10.2, 10.3}, t2[4] = {10.3, 10.4, 10.5, 10.6};
    Scan s;
    CHECK(!scan_assembler_add(&a, p, t1, m, 4, 1.0, &s));      /* only 0.3 s so far */
    CHECK(scan_assembler_add(&a, p, t2, m, 4, 2.0, &s));       /* 0.6 s >= 0.5 s: complete */
    CHECK(s.n == 8);
    CHECK_NEAR(s.t_start, 10.0, 1e-12);
    CHECK_NEAR(s.t_end, 10.6, 1e-12);
    CHECK_NEAR(scan_t_ref(&s), 10.3, 1e-12);
    CHECK_NEAR(s.rx_s, 2.0, 0);
    scan_free(&s);
    CHECK(!scan_assembler_add(&a, p, t1, m, 4, 3.0, &s));      /* the assembler started over */
    scan_assembler_free(&a);
}

static void test_recording_round_trip(void) {
    const char *path = "test_roundtrip.rec";
    Recorder *w = recorder_open(path);
    CHECK(w != NULL);
    uint8_t a[5] = {1, 2, 3, 4, 5}, b[36];
    for (int i = 0; i < 36; i++) b[i] = (uint8_t)(255 - i);
    recorder_write(w, STREAM_LIDAR, 12345.678901234, a, sizeof a);
    recorder_write(w, STREAM_IMU, -0.25, b, sizeof b);
    recorder_close(w);

    RecReader *r = recreader_open(path);
    CHECK(r != NULL);
    uint8_t buf[REC_MAX_PAYLOAD];
    int stream;
    double rx;
    size_t len;
    CHECK(recreader_next(r, &stream, &rx, buf, &len));
    CHECK(stream == STREAM_LIDAR && len == 5 && memcmp(buf, a, 5) == 0);
    CHECK(rx == 12345.678901234);
    CHECK(recreader_next(r, &stream, &rx, buf, &len));
    CHECK(stream == STREAM_IMU && len == 36 && memcmp(buf, b, 36) == 0);
    CHECK(rx == -0.25);
    CHECK(!recreader_next(r, &stream, &rx, buf, &len)); /* end of file */
    recreader_close(r);

    FILE *f = fopen(path, "wb");                         /* not a recording: must be refused */
    fputs("hello world, definitely not a recording", f);
    fclose(f);
    CHECK(recreader_open(path) == NULL);
    remove(path);
}

static void test_las_file_layout(void) {
    Vec3 pts[3] = {{1.0, 2.0, 3.0}, {1.5, 2.5, 3.5}, {-1.0, 0.0, 10.0}};
    const char *path = "test_layout.las";
    CHECK(save_las(pts, 3, path) == 0);
    FILE *f = fopen(path, "rb");
    CHECK(f != NULL);
    uint8_t h[227];
    CHECK(fread(h, 1, 227, f) == 227);
    CHECK(memcmp(h, "LASF", 4) == 0);
    CHECK(h[24] == 1 && h[25] == 2);                     /* version 1.2 */
    CHECK(h[94] == 227 && h[96] == 227);                 /* header size, offset to points */
    CHECK(h[107] == 3);                                  /* number of points */
    uint8_t rec[20];
    CHECK(fread(rec, 1, 20, f) == 20);                   /* first record: x = (1.0 - (-1.0)) / 0.001 = 2000 */
    CHECK(rec[0] == (2000 & 0xFF) && rec[1] == (2000 >> 8));
    fseek(f, 0, SEEK_END);
    CHECK(ftell(f) == 227 + 3 * 20);
    fclose(f);
    remove(path);
}

/* ---- ICP on a synthetic corner --------------------------------------------------------------- */
static void test_icp_recovers_known_pose(void) {
    PointCloud room;
    pc_init(&room);
    for (double a = 0; a <= 4.0; a += 0.05)
        for (double b = 0; b <= 3.0; b += 0.05) {
            pc_push(&room, v3(a, b, 0.0));   /* floor */
            pc_push(&room, v3(0.0, a, b));   /* wall x = 0 */
            pc_push(&room, v3(a, 0.0, b));   /* wall y = 0 */
        }
    PointCloud copy;
    pc_init(&copy);
    for (size_t i = 0; i < room.n; i++) pc_push(&copy, room.p[i]);

    Target tgt;
    target_init(&tgt);
    target_build(&tgt, &room, 0.15, 30);
    CHECK(room.n == 0); /* ownership moved into the target */

    Pose truth;                                   /* the scanner's real pose in the map */
    truth.R = mat3_from_rotvec(v3(0.012, -0.008, 0.015));
    truth.t = v3(0.05, -0.03, 0.02);
    Mat3 Rinv = mat3_transpose(truth.R);
    Vec3 tinv = mat3_apply(&Rinv, v3_scale(truth.t, -1.0));
    static Vec3 src[1500];
    size_t n = 0;
    for (size_t i = 0; i < copy.n && n < 1500; i += 3) src[n++] = v3_add(mat3_apply(&Rinv, copy.p[i]), tinv);

    IcpParams prm;
    icp_params_default(&prm);
    prm.sigma_r = 1.0;                            /* very loose priors: test the data term alone */
    prm.sigma_t = 10.0;
    IcpResult res = icp_register(src, n, &tgt, pose_identity(), &prm);
    CHECK_NEAR(res.T.t.x, truth.t.x, 1e-3);
    CHECK_NEAR(res.T.t.y, truth.t.y, 1e-3);
    CHECK_NEAR(res.T.t.z, truth.t.z, 1e-3);
    Vec3 dr = mat3_to_rotvec(mat3_mul(mat3_transpose(truth.R), res.T.R));
    CHECK(RAD2DEG(v3_norm(dr)) < 0.05);
    CHECK(res.fraction > 0.95);
    CHECK(res.rmse < 0.005);

    target_free(&tgt);
    pc_free(&copy);
}

/* ---- end to end ------------------------------------------------------------------------------ */
static void test_end_to_end(void) {
    const char *path = "test_sim.rec";
    CHECK(sim_write_recording(path, 14.0, SIM_MOTOR_DPS, 0.002, 1) > 0);

    PipelineConfig cfg;
    pipeline_config_default(&cfg);
    Pipeline *p = pipeline_create(&cfg, NULL);
    RecReader *r = recreader_open(path);
    CHECK(r != NULL);
    uint8_t buf[REC_MAX_PAYLOAD];
    int stream;
    double rx;
    size_t len;
    while (recreader_next(r, &stream, &rx, buf, &len)) pipeline_feed(p, stream, rx, buf, len);
    recreader_close(r);
    pipeline_flush(p);
    remove(path);

    /* --- trajectory error against the simulator's ground truth --- */
    size_t n = p->mapper.traj_n;
    const TrajEntry *tr = p->mapper.traj;
    CHECK(n >= 10);
    if (n >= 2) {
        Vec3 p0, pi, est0 = tr[0].T.t;
        Quat q0, qi;
        sim_truth_pose(tr[0].t - SIM_RX0, &p0, &q0);
        double yaw_est0 = atan2(tr[0].T.R.m[3], tr[0].T.R.m[0]);
        double yaw_true0 = atan2(quat_to_mat3(q0).m[3], quat_to_mat3(q0).m[0]);
        double sum2 = 0, max_pos = 0, max_yaw = 0, travelled = 0;
        int lost = 0;
        for (size_t i = 0; i < n; i++) {
            sim_truth_pose(tr[i].t - SIM_RX0, &pi, &qi);
            double e = v3_norm(v3_sub(v3_sub(tr[i].T.t, est0), v3_sub(pi, p0)));
            double yaw_est = atan2(tr[i].T.R.m[3], tr[i].T.R.m[0]);
            double yaw_true = atan2(quat_to_mat3(qi).m[3], quat_to_mat3(qi).m[0]);
            double ey = fabs(RAD2DEG((yaw_est - yaw_est0) - (yaw_true - yaw_true0)));
            sum2 += e * e;
            if (e > max_pos) max_pos = e;
            if (ey > max_yaw) max_yaw = ey;
            travelled = v3_norm(v3_sub(pi, p0));
            if (!tr[i].ok) lost++;
        }
        double rms = sqrt(sum2 / (double)n);
        printf("    scans=%zu travelled=%.2f m  pos err rms=%.3f max=%.3f m  yaw err max=%.2f deg  lost=%d\n",
               n, travelled, rms, max_pos, max_yaw, lost);
        CHECK(travelled > 1.0); /* the scanner really moved */
        CHECK(rms < 0.15);
        CHECK(max_yaw < 3.0);
    }

    /* --- the map --- */
    PointCloud map;
    pc_init(&map);
    mapper_map_points(&p->mapper, &map);
    CHECK(map.n > 5000);
    if (map.n) {
        Vec3 mn = map.p[0], mx = map.p[0];
        for (size_t i = 1; i < map.n; i++) {
            if (map.p[i].x < mn.x) mn.x = map.p[i].x; if (map.p[i].x > mx.x) mx.x = map.p[i].x;
            if (map.p[i].y < mn.y) mn.y = map.p[i].y; if (map.p[i].y > mx.y) mx.y = map.p[i].y;
            if (map.p[i].z < mn.z) mn.z = map.p[i].z; if (map.p[i].z > mx.z) mx.z = map.p[i].z;
        }
        printf("    map points=%zu  extent=(%.2f, %.2f, %.2f)  min=(%.2f, %.2f, %.2f)\n", map.n, mx.x - mn.x,
               mx.y - mn.y, mx.z - mn.z, mn.x, mn.y, mn.z);
        /* The map frame starts at the scanner (2.0, 2.0, 1.3) in the room [0..10] x [0..8] x [0..3],
         * so the map should span floor-to-ceiling (3 m) and reach the walls we can see. */
        CHECK_NEAR(mx.z - mn.z, 3.0, 0.15);
        CHECK_NEAR(mn.z, -1.3, 0.15);  /* floor */
        CHECK_NEAR(mn.x, -2.0, 0.15);  /* wall at x = 0 */
    }
    pc_free(&map);
    pipeline_destroy(p);
}


/* ---- front panel: buttons ---------------------------------------------------------------------- */
/* Hold the given button states for `dur` seconds, sampling every 10 ms like the real thread. */
static double g_t;
static void hold(Buttons *b, int p1, int p2, int p3, double dur) {
    int st[3] = {p1, p2, p3};
    for (double end = g_t + dur; g_t < end; g_t += 0.01) buttons_update(b, g_t, st);
}

static void test_buttons_click_chord_shutdown(void) {
    Buttons b;
    buttons_init(&b, 0.03, 3.0);
    g_t = 100.0;
    hold(&b, 0, 0, 0, 0.5);
    CHECK(buttons_take_events(&b) == 0);

    /* A normal click is reported on release, not on press. */
    hold(&b, 0, 1, 0, 0.2);
    CHECK(buttons_take_events(&b) == 0);
    hold(&b, 0, 0, 0, 0.1);
    CHECK(buttons_take_events(&b) == BTN_EVENT_2);
    CHECK(buttons_take_events(&b) == 0); /* and only once */

    /* A glitch shorter than the debounce time is ignored. */
    hold(&b, 1, 0, 0, 0.01);
    hold(&b, 0, 0, 0, 0.2);
    CHECK(buttons_take_events(&b) == 0);

    /* Contact bounce: on/off/on within a few ms, then held, is ONE click. */
    hold(&b, 1, 0, 0, 0.01); hold(&b, 0, 0, 0, 0.01); hold(&b, 1, 0, 0, 0.01); hold(&b, 0, 0, 0, 0.005);
    hold(&b, 1, 0, 0, 0.3);
    hold(&b, 0, 0, 0, 0.01); hold(&b, 1, 0, 0, 0.01); hold(&b, 0, 0, 0, 0.3);
    CHECK(buttons_take_events(&b) == BTN_EVENT_1);

    /* Two clicks before the program looks: both are kept. */
    hold(&b, 1, 0, 0, 0.1); hold(&b, 0, 0, 0, 0.1);
    hold(&b, 0, 0, 1, 0.1); hold(&b, 0, 0, 0, 0.1);
    CHECK(buttons_take_events(&b) == (BTN_EVENT_1 | BTN_EVENT_3));

    /* A chord (second button lands while the first is held) makes no clicks at all... */
    hold(&b, 1, 0, 0, 0.1);
    hold(&b, 1, 1, 0, 0.2);
    hold(&b, 0, 1, 0, 0.1);
    hold(&b, 0, 0, 0, 0.2);
    CHECK(buttons_take_events(&b) == 0);
    /* ...and it does not poison the next click. */
    hold(&b, 0, 0, 1, 0.1); hold(&b, 0, 0, 0, 0.1);
    CHECK(buttons_take_events(&b) == BTN_EVENT_3);

    /* All three held, released after 2 s: nothing fires. */
    hold(&b, 1, 0, 0, 0.05); hold(&b, 1, 1, 0, 0.05);       /* fingers land one after another */
    hold(&b, 1, 1, 1, 2.0);
    CHECK(!buttons_shutdown_fired(&b));
    CHECK(buttons_hold_progress(&b, g_t) > 0.5 && buttons_hold_progress(&b, g_t) < 0.8);
    hold(&b, 0, 0, 0, 0.3);
    CHECK(!buttons_shutdown_fired(&b));
    CHECK(buttons_take_events(&b) == 0);
    CHECK_NEAR(buttons_hold_progress(&b, g_t), 0.0, 1e-9);

    /* Held for the full 3 s: fires, and does not also click. */
    hold(&b, 1, 1, 1, 2.9);
    CHECK(!buttons_shutdown_fired(&b));
    hold(&b, 1, 1, 1, 0.2);
    CHECK(buttons_shutdown_fired(&b));
    hold(&b, 0, 0, 0, 0.3);
    CHECK(buttons_take_events(&b) == 0);

    /* Letting go of one of the three and re-pressing restarts the countdown. */
    Buttons c;
    buttons_init(&c, 0.03, 3.0);
    g_t = 0;
    hold(&c, 0, 0, 0, 0.1);
    hold(&c, 1, 1, 1, 2.0);
    hold(&c, 1, 1, 0, 0.1);
    hold(&c, 1, 1, 1, 2.0);
    CHECK(!buttons_shutdown_fired(&c));
    hold(&c, 1, 1, 1, 1.2);
    CHECK(buttons_shutdown_fired(&c));

    /* A button already down at power-up (or stuck) is not a click when it is released. */
    Buttons d;
    buttons_init(&d, 0.03, 3.0);
    g_t = 0;
    hold(&d, 1, 0, 0, 1.0);
    hold(&d, 0, 0, 0, 0.2);
    CHECK(buttons_take_events(&d) == 0);
    hold(&d, 1, 0, 0, 0.2); hold(&d, 0, 0, 0, 0.2);
    CHECK(buttons_take_events(&d) == BTN_EVENT_1);
}

static void test_led_patterns(void) {
    PanelState s;
    memset(&s, 0, sizeof s);
    s.rec = REC_IDLE;
    CHECK(led_pattern(&s, 10.0) == 0x2u);          /* idle: LED 2 (stopped) */
    s.slam_on = 1;
    CHECK(led_pattern(&s, 10.0) == 0x6u);          /* + LED 3 */
    s.rec = REC_OK;
    CHECK(led_pattern(&s, 10.0) == 0x5u);          /* recording + SLAM: LED 1 and 3 */
    s.slam_on = 0;
    CHECK(led_pattern(&s, 10.0) == 0x1u);
    s.rec = REC_WAITING;                           /* slow blink: both states occur within a second */
    int on = 0, off = 0;
    for (double t = 0; t < 1.0; t += 0.01) { if (led_pattern(&s, t) & 1u) on++; else off++; }
    CHECK(on > 30 && off > 30);
    s.rec = REC_SAVING;                            /* LED 2 blinks, LED 1 stays off */
    on = off = 0;
    for (double t = 0; t < 1.0; t += 0.01) {
        unsigned l = led_pattern(&s, t);
        CHECK((l & 1u) == 0);
        if (l & 2u) on++; else off++;
    }
    CHECK(on > 30 && off > 30);
    s.rec = REC_OK;
    s.hold_progress = 0.5;                         /* shutdown hold under way: all LEDs flash together */
    for (double t = 0; t < 1.0; t += 0.01) { unsigned l = led_pattern(&s, t); CHECK(l == 0 || l == 7u); }
    s.shutting_down = 1;                           /* shutting down: exactly one LED lit, moving */
    unsigned seen = 0;
    for (double t = 0; t < 2.0; t += 0.01) {
        unsigned l = led_pattern(&s, t);
        CHECK(l == 1u || l == 2u || l == 4u);
        seen |= l;
    }
    CHECK(seen == 7u);
}

/* ---- LAZ writer (decoded for real by tests/verify_laz.py with an independent decoder) ------------- */
static uint64_t rd_u64(const uint8_t *p) { uint64_t v = 0; for (int i = 7; i >= 0; i--) v = (v << 8) | p[i]; return v; }
static uint32_t rd_u32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static void test_laz_file_layout(void) {
    enum { N = 50001 };                            /* one full chunk + one single-point chunk */
    static Vec3 pts[N];
    for (int i = 0; i < N; i++) pts[i] = v3(0.01 * (i % 700) - 3.0, 0.02 * (i % 300), -1.0 + 0.001 * (i % 50));
    const char *path = "test_layout.laz";
    CHECK(save_laz(pts, N, path) == 0);
    FILE *f = fopen(path, "rb");
    CHECK(f != NULL);
    if (!f) return;
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    static uint8_t buf[400];
    CHECK(fread(buf, 1, sizeof buf, f) == sizeof buf);
    CHECK(memcmp(buf, "LASF", 4) == 0);
    CHECK(buf[24] == 1 && buf[25] == 2);           /* LAS 1.2 */
    CHECK(rd_u32(buf + 96) == 227 + 54 + 40);      /* offset to point data: header + one VLR */
    CHECK(rd_u32(buf + 100) == 1);                 /* one VLR */
    CHECK(buf[104] == 0x80);                       /* point format 0 with the "compressed" bit */
    CHECK(rd_u32(buf + 107) == N);
    CHECK(memcmp(buf + 227 + 2, "laszip encoded", 14) == 0);
    CHECK(buf[227 + 18] == (22204 & 0xFF) && buf[227 + 19] == (22204 >> 8));
    uint32_t data_off = rd_u32(buf + 96);
    uint64_t table = rd_u64(buf + data_off);       /* where the chunk table starts */
    CHECK(table > data_off + 8 && (long)table < size);
    uint8_t tab[8];
    fseek(f, (long)table, SEEK_SET);
    CHECK(fread(tab, 1, 8, f) == 8);
    CHECK(rd_u32(tab) == 0);                       /* chunk table version */
    CHECK(rd_u32(tab + 4) == 2);                   /* two chunks */
    fclose(f);

    /* the temporary file was renamed away, and an unusable coordinate is refused, not wrapped */
    FILE *t = fopen("test_layout.laz.tmp", "rb");
    CHECK(t == NULL);
    if (t) fclose(t);
    Vec3 bad[2] = {{0, 0, 0}, {1e7, 0, 0}};        /* 1e7 m at 1 mm does not fit in 32 bits */
    CHECK(save_laz(bad, 2, "test_bad.laz") != 0);
    CHECK(fopen("test_bad.laz", "rb") == NULL);
    remove(path);
}

/* ---- fixed (SLAM off) and mobile (SLAM on) modes ------------------------------------------------ */
static void test_slam_off_freezes_pose(void) {
    const char *path = "test_sim_fixed.rec";
    CHECK(sim_write_recording(path, 14.0, SIM_MOTOR_DPS, 0.002, 1) > 0);

    PipelineConfig cfg;
    pipeline_config_default(&cfg);
    Pipeline *p = pipeline_create(&cfg, NULL);
    CHECK(pipeline_health(p) == PIPE_WAITING);
    RecReader *r = recreader_open(path);
    CHECK(r != NULL);
    uint8_t buf[REC_MAX_PAYLOAD];
    int stream;
    double rx;
    size_t len;
    size_t frozen_at = 0;
    Vec3 frozen_t = v3(0, 0, 0);
    Mat3 frozen_R = mat3_identity();
    int saw_starting = 0;
    while (recreader_next(r, &stream, &rx, buf, &len)) {
        pipeline_feed(p, stream, rx, buf, len);
        if (pipeline_health(p) == PIPE_STARTING) saw_starting = 1;
        if (!frozen_at && p->mapper.traj_n >= 12) {            /* flip to fixed mode part-way through */
            pipeline_set_slam(p, 0);
            frozen_at = p->mapper.traj_n;
            frozen_t = p->mapper.T.t;
            frozen_R = p->mapper.T.R;
        }
    }
    recreader_close(r);
    pipeline_flush(p);
    remove(path);

    CHECK(saw_starting);                                       /* the start-up phase was reported while SLAM was on */
    CHECK(frozen_at >= 12 && p->mapper.traj_n > frozen_at + 3); /* scans kept arriving in fixed mode */
    CHECK(p->mapper.slam_enabled == 0);
    int all_frozen = 1, all_ok = 1;
    for (size_t i = frozen_at; i < p->mapper.traj_n; i++) {
        const TrajEntry *e = &p->mapper.traj[i];
        if (v3_norm(v3_sub(e->T.t, frozen_t)) > 1e-12) all_frozen = 0;
        for (int k = 0; k < 9; k++) if (fabs(e->T.R.m[k] - frozen_R.m[k]) > 1e-12) all_frozen = 0;
        if (!e->ok) all_ok = 0;
    }
    CHECK(all_frozen);                                         /* pose exactly where SLAM was switched off */
    CHECK(all_ok);                                             /* nothing is "lost" in fixed mode */
    CHECK(pipeline_health(p) == PIPE_OK);

    /* switching back on resumes tracking from the frozen pose with zero velocity */
    pipeline_set_slam(p, 1);
    CHECK(p->mapper.slam_enabled == 1);
    CHECK(v3_norm(p->mapper.v) == 0.0);
    CHECK(p->mapper.since_target >= p->mapper.cfg.target_refresh);
    pipeline_destroy(p);

    /* a recording made entirely in fixed mode: the pose never leaves the start pose */
    CHECK(sim_write_recording(path, 8.0, SIM_MOTOR_DPS, 0.002, 2) > 0);
    p = pipeline_create(&cfg, NULL);
    pipeline_set_slam(p, 0);
    r = recreader_open(path);
    while (r && recreader_next(r, &stream, &rx, buf, &len)) pipeline_feed(p, stream, rx, buf, len);
    if (r) recreader_close(r);
    pipeline_flush(p);
    remove(path);
    CHECK(p->mapper.traj_n >= 5);
    int same = 1;
    for (size_t i = 1; i < p->mapper.traj_n; i++)
        if (v3_norm(v3_sub(p->mapper.traj[i].T.t, p->mapper.traj[0].T.t)) > 1e-12) same = 0;
    CHECK(same);
    PointCloud map;
    pc_init(&map);
    mapper_map_points(&p->mapper, &map);
    CHECK(map.n > 2000);
    pc_free(&map);
    pipeline_destroy(p);
}

/* ---- platform helpers used by the device mode ---------------------------------------------------- */
static void test_platform_file_helpers(void) {
    char dir[64];
    snprintf(dir, sizeof dir, "test_dir_new_%ld", (long)time(NULL));
    CHECK(plat_mkdir_new(dir) == 0);
    CHECK(plat_mkdir_new(dir) != 0);               /* must refuse to reuse an existing folder */
    RMDIR(dir);

    FILE *a = fopen("test_a.txt", "wb"), *b = fopen("test_b.txt", "wb");
    CHECK(a && b);
    if (a && b) { fputs("old", a); fputs("new", b); }
    if (a) fclose(a);
    if (b) fclose(b);
    CHECK(plat_rename_replace("test_b.txt", "test_a.txt") == 0); /* replaces the existing file */
    a = fopen("test_a.txt", "rb");
    char got[8] = {0};
    CHECK(a != NULL);
    if (a) { CHECK(fread(got, 1, 3, a) == 3); fclose(a); }
    CHECK(memcmp(got, "new", 3) == 0);
    CHECK(fopen("test_b.txt", "rb") == NULL);
    remove("test_a.txt");

    CHECK(plat_free_mb(".") > 1.0);
}

int main(void) {
    printf("packets\n");
    RUN(test_lidar_point_geometry);
    RUN(test_motor_angle_sign_extension);
    RUN(test_lidar_to_base);
    RUN(test_bad_packets_rejected);
    RUN(test_imu_packet);
    printf("clock sync\n");
    RUN(test_hour_wrap_is_continuous);
    RUN(test_tracks_least_delayed_packet);
    printf("IMU filter\n");
    RUN(test_gravity_pulls_tilt_to_truth);
    RUN(test_gyro_integration_and_bias);
    RUN(test_interpolation_between_samples);
    printf("maths toolbox and data structures\n");
    RUN(test_rotation_conversions);
    RUN(test_slerp_and_taking);
    RUN(test_linear_algebra);
    RUN(test_voxel_grid);
    RUN(test_kdtree_matches_brute_force);
    RUN(test_scan_assembler);
    RUN(test_recording_round_trip);
    RUN(test_las_file_layout);
    printf("front panel and LAZ\n");
    RUN(test_buttons_click_chord_shutdown);
    RUN(test_led_patterns);
    RUN(test_laz_file_layout);
    RUN(test_platform_file_helpers);
    printf("registration\n");
    RUN(test_icp_recovers_known_pose);
    printf("end to end (simulated room)\n");
    RUN(test_end_to_end);
    RUN(test_slam_off_freezes_pose);

    printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
