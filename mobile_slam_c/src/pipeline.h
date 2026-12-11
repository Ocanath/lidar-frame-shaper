/*
 * pipeline.h - glue: raw datagrams in, poses and a map out.
 * Used identically by live mode and replay.
 */
#ifndef PIPELINE_H
#define PIPELINE_H

#include <stdint.h>

#include "imu.h"
#include "mapper.h"
#include "packets.h"
#include "recording.h"
#include "timesync.h"

#define PENDING_CAP 32 /* scans waiting for the IMU to catch up (a ring buffer) */

typedef struct {
    double dist_unit;
    double zadjust_deg;
    double imu_rpy_deg[3];  /* IMU frame -> base frame, extrinsic xyz Euler angles */
    double imu_time_offset; /* add to IMU timestamps (s); + means the IMU is later */
    double scan_period;
    int use_imu;
    double imu_wait_s;      /* how long to wait for IMU data to cover a scan */
    MapperConfig mapper;
} PipelineConfig;

void pipeline_config_default(PipelineConfig *c);

typedef struct {
    unsigned long lidar_pkts, imu_pkts, bad_pkts, scans, dropped_no_imu;
} PipelineStats;

/* A function the pipeline calls to print a message. NULL = stay silent. */
typedef void (*LogFn)(const char *msg);

typedef struct {
    PipelineConfig cfg;
    LogFn log;
    ImuOrientation imu;
    ClockSync lidar_sync, imu_sync;
    ScanAssembler assembler;
    Mapper mapper;
    Scan pending[PENDING_CAP];
    int pend_head, pend_count;
    double now;
    int has_last;
    PoseEstimate last;
    PipelineStats stats;
    int warned_imu;
    LidarPacket pkt;        /* scratch space reused for every packet (it is ~15 KB) */
    Vec3 base_pts[MAX_POINTS_PER_PACKET];
    double times[MAX_POINTS_PER_PACKET];
} Pipeline;

Pipeline *pipeline_create(const PipelineConfig *cfg, LogFn log);
void pipeline_destroy(Pipeline *p);

/* Hand the pipeline one datagram. `rx_s` is the local time it arrived. */
void pipeline_feed(Pipeline *p, int stream, double rx_s, const uint8_t *payload, size_t len);
/* End of input: process every scan still waiting. */
void pipeline_flush(Pipeline *p);
/* SLAM on (mobile) / off (fixed scanner). See mapper_set_slam. */
void pipeline_set_slam(Pipeline *p, int on);

/* A coarse health indicator for the front-panel LEDs. */
typedef enum {
    PIPE_WAITING = 0,   /* no scan has been processed yet (waiting for the IMU / first data) */
    PIPE_STARTING,      /* SLAM on, still in the start-up phase: hold the scanner still */
    PIPE_OK,
    PIPE_LOST           /* SLAM is rejecting scans */
} PipelineHealth;
PipelineHealth pipeline_health(const Pipeline *p);

/* One-line progress summary. */
void pipeline_status_line(const Pipeline *p, char *buf, size_t buf_size);

#endif
