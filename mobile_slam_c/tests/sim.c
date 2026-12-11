#include "sim.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "packets.h"
#include "recording.h"

#define G 9.80665
#define SEQ_S 55.296e-6
#define LASER_S 2.304e-6
#define PKT_S (24 * SEQ_S) /* 12 blocks x 2 sequences */
#define LIDAR_EPOCH_S 3593.0 /* the lidar clock starts 7 s before the top of the hour -> wraps mid-run */
#define IMU_EPOCH_S 20.0

static const double VERT[16] = {-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15};

static const Vec3 ROOM_MIN = {0, 0, 0}, ROOM_MAX = {10, 8, 3};
static const struct { Vec3 lo, hi; } BOXES[5] = {
    {{5.5, 1.0, 0.0}, {6.5, 2.2, 0.7}},
    {{7.5, 5.0, 0.0}, {8.5, 6.5, 2.0}},
    {{1.0, 5.5, 0.0}, {2.2, 7.5, 1.6}},
    {{6.0, 4.2, 0.0}, {6.4, 4.6, 3.0}},
    {{2.5, 3.8, 0.0}, {3.2, 4.4, 0.6}},
};

/* ---- random numbers: xorshift64* + Box-Muller ---------------------------------------------- */
typedef struct { uint64_t s; } Rng;

static double rng_uniform(Rng *r) { /* uniform in (0,1) */
    r->s ^= r->s >> 12;
    r->s ^= r->s << 25;
    r->s ^= r->s >> 27;
    uint64_t x = r->s * 0x2545F4914F6CDD1DULL;
    return ((double)(x >> 11) + 0.5) / 9007199254740992.0;
}
static double rng_normal(Rng *r, double sigma) {
    return sigma * sqrt(-2.0 * log(rng_uniform(r))) * cos(2.0 * SLAM_PI * rng_uniform(r));
}

/* ---- ground-truth motion --------------------------------------------------------------------- */
void sim_truth_pose(double t, Vec3 *pos, Quat *rot) {
    double s = t - SIM_STILL_S;
    if (s < 0) s = 0;
    double dist = s - (1.0 - exp(-2.0 * s)) / 2.0; /* eases into motion */
    *pos = v3(2.0 + 0.22 * dist, 2.0 + 0.12 * dist, 1.3);
    double yaw = DEG2RAD(25.0) * sin(0.3 * s);
    double pitch = DEG2RAD(2.0) * sin(0.4 * s);
    double roll = DEG2RAD(3.0) * sin(0.5 * s);
    *rot = quat_from_euler_xyz(roll, pitch, yaw); /* = Rz(yaw) Ry(pitch) Rx(roll) */
}

/* ---- ray casting ------------------------------------------------------------------------------ */
static inline double comp(Vec3 v, int i) { return i == 0 ? v.x : (i == 1 ? v.y : v.z); }

/* Distance along the ray o + t*d to the nearest surface (room walls from inside, or a box). */
static double cast_ray(Vec3 o, Vec3 d) {
    double best = INFINITY;
    for (int a = 0; a < 3; a++) { /* leave the room through the nearest wall */
        double da = comp(d, a);
        if (fabs(da) < 1e-12) continue;
        double wall = da > 0 ? comp(ROOM_MAX, a) : comp(ROOM_MIN, a);
        double t = (wall - comp(o, a)) / da;
        if (t < best) best = t;
    }
    for (int b = 0; b < 5; b++) { /* slab test against each box */
        double tn = -INFINITY, tf = INFINITY;
        int miss = 0;
        for (int a = 0; a < 3 && !miss; a++) {
            double da = comp(d, a), oa = comp(o, a), lo = comp(BOXES[b].lo, a), hi = comp(BOXES[b].hi, a);
            if (fabs(da) < 1e-12) {
                if (oa < lo || oa > hi) miss = 1;
            } else {
                double t1 = (lo - oa) / da, t2 = (hi - oa) / da;
                if (t1 > t2) { double tmp = t1; t1 = t2; t2 = tmp; }
                if (t1 > tn) tn = t1;
                if (t2 < tf) tf = t2;
            }
        }
        if (!miss && tn <= tf && tn > 0 && tn < best) best = tn;
    }
    return best;
}

/* ---- events ----------------------------------------------------------------------------------- */
typedef struct {
    double rx;
    int stream;
    size_t len;
    uint8_t data[LIDAR_PACKET_LEN];
} Event;

static int cmp_event(const void *a, const void *b) {
    double x = ((const Event *)a)->rx, y = ((const Event *)b)->rx;
    return (x > y) - (x < y);
}

static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_f32(uint8_t *p, float f) { uint32_t b; memcpy(&b, &f, 4); put_u32(p, b); }

static double pymod(double a, double b) { double r = fmod(a, b); return r < 0 ? r + b : r; }

/* ---- LiDAR packets ---------------------------------------------------------------------------- */
static void make_lidar_packet(Event *ev, long p, double motor_dps, double dist_unit, Rng *rng) {
    uint8_t *buf = ev->data;
    memset(buf, 0, 1242);
    double t_pkt = (double)p * PKT_S;

    for (int b = 0; b < 12; b++) {
        uint8_t *blk = buf + b * 103;
        blk[0] = 0xFF;
        blk[1] = 0xEE;

        double az_k0 = floor(pymod((t_pkt + 2 * b * SEQ_S) * 3600.0, 360.0) * 100.0 + 0.5); /* u16 centidegrees */
        uint16_t az_u16 = (uint16_t)az_k0;
        blk[2] = (uint8_t)(az_u16 & 0xFF);
        blk[3] = (uint8_t)(az_u16 >> 8);

        double t_blk = t_pkt + 2 * b * SEQ_S;
        double motor = DEG2RAD(motor_dps) * t_blk;
        long motor_q = (long)floor((pymod(motor + SLAM_PI, 2 * SLAM_PI) - SLAM_PI) * 16384.0 + 0.5); /* Q14 */
        uint32_t mq = (uint32_t)motor_q & 0xFFFFFF;
        blk[4] = (uint8_t)(mq & 0xFF);
        blk[5] = (uint8_t)((mq >> 8) & 0xFF);
        blk[6] = (uint8_t)((mq >> 16) & 0xFF);
        double motor_rad = (double)motor_q / 16384.0;
        double cm = cos(motor_rad), sm = sin(motor_rad);

        for (int k = 0; k < 2; k++) {
            double t_seq = t_pkt + (2 * b + k) * SEQ_S;
            double az_deg = (k == 0) ? az_k0 / 100.0 : pymod(t_seq * 3600.0, 360.0);
            double az = DEG2RAD(az_deg);
            for (int l = 0; l < 16; l++) {
                double el = DEG2RAD(VERT[l]);
                Vec3 d_lidar = v3(cos(el) * sin(az), cos(el) * cos(az), sin(el));
                /* mount, written out explicitly: lidar x->base y, lidar y->base z, lidar z->base x */
                Vec3 base = v3(d_lidar.z, d_lidar.x, d_lidar.y);
                Vec3 d_base = v3(cm * base.x - sm * base.y, sm * base.x + cm * base.y, base.z);

                double t_fire = t_seq + l * LASER_S;
                Vec3 pos;
                Quat rot;
                sim_truth_pose(t_fire, &pos, &rot);
                double range = cast_ray(pos, quat_rotate(rot, d_base)) + rng_normal(rng, 0.01);
                double raw = floor(range / dist_unit + 0.5);
                if (raw < 1 || raw > 65535) raw = 0;
                uint16_t r16 = (uint16_t)raw;
                uint8_t *ch = blk + 7 + 3 * (k * 16 + l);
                ch[0] = (uint8_t)(r16 & 0xFF);
                ch[1] = (uint8_t)(r16 >> 8);
                ch[2] = 100; /* reflectivity */
            }
        }
    }
    int64_t ts = (int64_t)((t_pkt + LIDAR_EPOCH_S) * 1e6) % 3600000000LL;
    put_u32(buf + 1236, (uint32_t)ts);
    buf[1240] = 0x37;
    buf[1241] = 0x22;
    ev->stream = STREAM_LIDAR;
    ev->len = 1242;
    ev->rx = SIM_RX0 + t_pkt + PKT_S + 0.001 + fabs(rng_normal(rng, 0.0005));
}

/* ---- IMU packets ------------------------------------------------------------------------------ */
static void make_imu_packet(Event *ev, long i, double rate, const double bias_dps[3], Rng *rng) {
    const double h = 1e-3;
    double t = (double)i / rate;
    Vec3 p0, p1, p2;
    Quat q0, q1, q2;
    sim_truth_pose(t - h, &p0, &q0);
    sim_truth_pose(t, &p1, &q1);
    sim_truth_pose(t + h, &p2, &q2);

    Vec3 w_body = v3_scale(quat_to_rotvec(quat_mul(quat_conj(q1), q2)), 1.0 / h); /* body-frame angular rate */
    Vec3 a_world = v3_scale(v3_add(v3_sub(p2, v3_scale(p1, 2.0)), p0), 1.0 / (h * h));
    Vec3 f_body = quat_rotate(quat_conj(q1), v3_add(a_world, v3(0, 0, G))); /* specific force */

    float gyro[3] = {(float)(RAD2DEG(w_body.x) + bias_dps[0] + rng_normal(rng, 0.05)),
                     (float)(RAD2DEG(w_body.y) + bias_dps[1] + rng_normal(rng, 0.05)),
                     (float)(RAD2DEG(w_body.z) + bias_dps[2] + rng_normal(rng, 0.05))};
    float accel[3] = {(float)(f_body.x + rng_normal(rng, 0.05)), (float)(f_body.y + rng_normal(rng, 0.05)),
                      (float)(f_body.z + rng_normal(rng, 0.05))};

    uint64_t t_us = (uint64_t)((t + IMU_EPOCH_S) * 1e6);
    uint8_t *d = ev->data;
    put_u32(d, (uint32_t)i);
    put_u32(d + 4, (uint32_t)(t_us & 0xFFFFFFFFu));
    put_u32(d + 8, (uint32_t)(t_us >> 32));
    for (int k = 0; k < 3; k++) put_f32(d + 12 + 4 * k, accel[k]);
    for (int k = 0; k < 3; k++) put_f32(d + 24 + 4 * k, gyro[k]);
    ev->stream = STREAM_IMU;
    ev->len = 36;
    ev->rx = SIM_RX0 + t + 0.002 + fabs(rng_normal(rng, 0.001));
}

long sim_write_recording(const char *path, double duration, double motor_dps, double dist_unit, unsigned seed) {
    Rng rng = {0x9E3779B97F4A7C15ULL ^ ((uint64_t)seed * 0xD1B54A32D192ED03ULL) ^ 1};
    const double imu_rate = 100.0;
    const double gyro_bias_dps[3] = {0.5, -0.3, 0.2};
    long n_pkts = (long)(duration / PKT_S);
    long n_imu = (long)(duration * imu_rate);
    long total = n_pkts + n_imu;

    Event *ev = (Event *)xmalloc((size_t)total * sizeof(Event));
    for (long p = 0; p < n_pkts; p++) make_lidar_packet(&ev[p], p, motor_dps, dist_unit, &rng);
    for (long i = 0; i < n_imu; i++) make_imu_packet(&ev[n_pkts + i], i, imu_rate, gyro_bias_dps, &rng);
    qsort(ev, (size_t)total, sizeof(Event), cmp_event); /* deliver in arrival order, like a real network */

    Recorder *rec = recorder_open(path);
    if (!rec) { free(ev); return -1; }
    for (long i = 0; i < total; i++) recorder_write(rec, ev[i].stream, ev[i].rx, ev[i].data, ev[i].len);
    recorder_close(rec);
    free(ev);
    return total;
}
