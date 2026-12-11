/*
 * packets.h - decoders for the two UDP streams the mapper consumes.
 *
 * 1. LiDAR: the "modified" 1242-byte VLP-16 packets forwarded by lidar_frame_parser
 *    (lidar-frame-shaper/src/lidar.cpp, LidarSystem::decodePacket):
 *
 *      12 blocks x 103 bytes: [0xFF 0xEE][azimuth u16 LE, 0.01 deg][motor angle s24 LE, Q14 rad]
 *                             [32 channels x (distance u16 LE, reflectivity u8)]
 *      footer (6 bytes) at byte 1236: [timestamp u32 LE, us since top of hour][return mode][model id]
 *
 *    Each block holds two firing sequences of 16 lasers (channels 0-15, then 16-31).
 *
 * 2. IMU: the 36-byte packets sent by bmi088_test (rpi_driver/src/udp_stream.h):
 *
 *      struct { u32 seq; u64 t_us; float ax, ay, az (m/s^2); float gx, gy, gz (deg/s); }
 *
 * All multi-byte fields are little-endian. We decode them byte by byte (never by casting the
 * buffer to a struct) so the code is correct on any CPU and any struct padding rules.
 */
#ifndef PACKETS_H
#define PACKETS_H

#include <stddef.h>
#include <stdint.h>

#include "slam_math.h"

#define LIDAR_PACKET_LEN 1242
#define N_BLOCKS 12
#define BLOCK_LEN 103
#define FOOTER_OFFSET (N_BLOCKS * BLOCK_LEN) /* 1236 */
#define CHANNELS_PER_BLOCK 32
#define MAX_POINTS_PER_PACKET (N_BLOCKS * CHANNELS_PER_BLOCK) /* 384 */
#define IMU_PACKET_LEN 36

/* VLP-16 timing (single return): one firing sequence every 55.296 us, 16 lasers 2.304 us apart. */
#define SEQ_PERIOD_US 55.296
#define LASER_PERIOD_US 2.304
#define BLOCK_PERIOD_US (2.0 * SEQ_PERIOD_US) /* a block = 2 sequences = 110.592 us */

/* The VLP-16 manual specifies 2 mm distance units. The existing viewer/parser code uses 0.01
 * (1 cm). Override with --dist-unit if your scans come out the wrong size. */
#define DEFAULT_DIST_UNIT_M 0.002

typedef struct {
    uint32_t ts_us;                          /* footer timestamp: us since top of the hour (LiDAR clock) */
    int n;                                   /* number of valid points below */
    Vec3 pts[MAX_POINTS_PER_PACKET];         /* points in the LiDAR sensor frame, metres */
    double motor_rad[MAX_POINTS_PER_PACKET]; /* motor angle at each point's block */
    double t_off_s[MAX_POINTS_PER_PACKET];   /* firing time relative to the packet timestamp, seconds */
} LidarPacket;

typedef struct {
    uint32_t seq;
    uint64_t t_us;                           /* us since bmi088_test started (Pi CLOCK_MONOTONIC) */
    Vec3 accel;                              /* m/s^2 */
    Vec3 gyro_dps;                           /* deg/s */
} ImuSample;

/* Decode one 1242-byte modified packet. Returns 1 on success, 0 if the packet is malformed
 * or contains no returns (out is then unspecified). */
int decode_lidar_packet(const uint8_t *data, size_t len, double dist_unit, LidarPacket *out);

/* Returns 1 on success, 0 if `len` is wrong. */
int decode_imu_packet(const uint8_t *data, size_t len, ImuSample *out);

/* LiDAR sensor frame -> scanner base frame (z up along the motor axis).
 * Equivalent to R = Rz(motor) * lidar_link_rot * Rz(zadjust) applied to each point.
 * `out` may be the same array as `pts`. */
void lidar_to_base(const Vec3 *pts, const double *motor_rad, size_t n, double zadjust_rad, Vec3 *out);

#endif
