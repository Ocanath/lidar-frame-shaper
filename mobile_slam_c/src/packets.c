#include "packets.h"

#include <math.h>
#include <string.h>

/* The 16 vertical angles of the VLP-16 lasers, in firing order (degrees). */
static const double VERT_ANGLES_DEG[16] = {-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15};

/* Little-endian readers: assemble a number from bytes, lowest byte first. */
static inline uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t rd_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint64_t rd_u64(const uint8_t *p) { return (uint64_t)rd_u32(p) | ((uint64_t)rd_u32(p + 4) << 32); }
static inline float rd_f32(const uint8_t *p) {
    uint32_t bits = rd_u32(p);
    float f;
    memcpy(&f, &bits, sizeof f); /* reinterpret the 32 bits as an IEEE float (the legal way in C) */
    return f;
}

/* Python's `a % b` for positive b: always in [0, b). C's fmod keeps the sign of a. */
static double pymod(double a, double b) {
    double r = fmod(a, b);
    return r < 0 ? r + b : r;
}

int decode_lidar_packet(const uint8_t *data, size_t len, double dist_unit, LidarPacket *out) {
    if (len != LIDAR_PACKET_LEN) return 0;

    /* Per-block header: azimuth and motor angle. */
    int valid[N_BLOCKS];
    double az[N_BLOCKS], motor[N_BLOCKS];
    int any_valid = 0;
    for (int b = 0; b < N_BLOCKS; b++) {
        const uint8_t *blk = data + b * BLOCK_LEN;
        valid[b] = (blk[0] == 0xFF && blk[1] == 0xEE);
        any_valid |= valid[b];
        az[b] = rd_u16(blk + 2) * 0.01; /* degrees */

        int32_t raw = (int32_t)(blk[4] | (blk[5] << 8) | (blk[6] << 16));
        if (raw & 0x800000) raw -= 0x1000000; /* sign-extend 24 -> 32 bits */
        motor[b] = raw / 16384.0;             /* Q14 fixed point -> radians */
    }
    if (!any_valid) return 0;

    out->ts_us = rd_u32(data + FOOTER_OFFSET);

    /* The second firing sequence in a block happens half a block later: interpolate its azimuth
     * from how far the azimuth advances to the next block (the last block reuses the previous step). */
    double az2[N_BLOCKS], step[N_BLOCKS];
    for (int b = 0; b < N_BLOCKS - 1; b++) step[b] = pymod(az[b + 1] - az[b], 360.0);
    step[N_BLOCKS - 1] = step[N_BLOCKS - 2];
    for (int b = 0; b < N_BLOCKS; b++) az2[b] = pymod(az[b] + step[b] / 2.0, 360.0);

    double cos_el[16], sin_el[16];
    for (int l = 0; l < 16; l++) {
        cos_el[l] = cos(DEG2RAD(VERT_ANGLES_DEG[l]));
        sin_el[l] = sin(DEG2RAD(VERT_ANGLES_DEG[l]));
    }

    int n = 0;
    for (int b = 0; b < N_BLOCKS; b++) {
        if (!valid[b]) continue;
        const uint8_t *ch = data + b * BLOCK_LEN + 7;
        for (int c = 0; c < CHANNELS_PER_BLOCK; c++) {
            double dist = rd_u16(ch + 3 * c) * dist_unit;
            if (!(dist > 0)) continue; /* 0 = no return */
            int seq = c / 16, laser = c % 16;
            double azr = DEG2RAD(seq == 0 ? az[b] : az2[b]);
            out->pts[n] = v3(dist * cos_el[laser] * sin(azr), dist * cos_el[laser] * cos(azr), dist * sin_el[laser]);
            out->motor_rad[n] = motor[b];
            out->t_off_s[n] = (b * BLOCK_PERIOD_US + seq * SEQ_PERIOD_US + laser * LASER_PERIOD_US) * 1e-6;
            n++;
        }
    }
    out->n = n;
    return n > 0;
}

int decode_imu_packet(const uint8_t *data, size_t len, ImuSample *out) {
    if (len != IMU_PACKET_LEN) return 0;
    out->seq = rd_u32(data);
    out->t_us = rd_u64(data + 4);
    out->accel = v3(rd_f32(data + 12), rd_f32(data + 16), rd_f32(data + 20));
    out->gyro_dps = v3(rd_f32(data + 24), rd_f32(data + 28), rd_f32(data + 32));
    return 1;
}

void lidar_to_base(const Vec3 *pts, const double *motor_rad, size_t n, double zadjust_rad, Vec3 *out) {
    /* Same fixed rotation as `lidar_link_rot` in opengl_boilerplate/src/lidar.cpp. */
    Mat3 link = mat3_mul(mat3_rot_y(SLAM_PI / 2), mat3_rot_z(SLAM_PI / 2));
    Mat3 m = mat3_mul(link, mat3_rot_z(zadjust_rad));
    for (size_t i = 0; i < n; i++) {
        Vec3 q = mat3_apply(&m, pts[i]);
        double c = cos(motor_rad[i]), s = sin(motor_rad[i]);
        out[i] = v3(c * q.x - s * q.y, s * q.x + c * q.y, q.z); /* spin about z by the motor angle */
    }
}
