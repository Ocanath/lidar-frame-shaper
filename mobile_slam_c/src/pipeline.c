#include "pipeline.h"

#include <stdio.h>
#include <string.h>

void pipeline_config_default(PipelineConfig *c) {
    memset(c, 0, sizeof *c);
    c->dist_unit = DEFAULT_DIST_UNIT_M;
    c->scan_period = 0.5;
    c->use_imu = 1;
    c->imu_wait_s = 1.0;
    mapper_config_default(&c->mapper);
}

Pipeline *pipeline_create(const PipelineConfig *cfg, LogFn log) {
    Pipeline *p = (Pipeline *)xcalloc(1, sizeof *p);
    p->cfg = *cfg;
    p->log = log;
    Quat extrinsic = quat_from_euler_xyz(DEG2RAD(cfg->imu_rpy_deg[0]), DEG2RAD(cfg->imu_rpy_deg[1]),
                                         DEG2RAD(cfg->imu_rpy_deg[2]));
    imu_init(&p->imu, extrinsic);
    clocksync_init(&p->lidar_sync, 3600000000LL, 2e-4); /* the LiDAR clock wraps every hour */
    clocksync_init(&p->imu_sync, 0, 2e-4);              /* the IMU clock does not */
    scan_assembler_init(&p->assembler, cfg->scan_period);
    mapper_init(&p->mapper, &cfg->mapper);
    return p;
}

void pipeline_destroy(Pipeline *p) {
    if (!p) return;
    for (int i = 0; i < p->pend_count; i++) scan_free(&p->pending[(p->pend_head + i) % PENDING_CAP]);
    scan_assembler_free(&p->assembler);
    mapper_free(&p->mapper);
    imu_free(&p->imu);
    free(p);
}

static void say(const Pipeline *p, const char *msg) {
    if (p->log) p->log(msg);
}

/* ---- the pending-scan ring buffer ------------------------------------------------------ */
static Scan *pending_front(Pipeline *p) { return &p->pending[p->pend_head]; }

static void pending_pop(Pipeline *p) {
    p->pend_head = (p->pend_head + 1) % PENDING_CAP;
    p->pend_count--;
}

static void pending_push(Pipeline *p, const Scan *s) {
    if (p->pend_count == PENDING_CAP) { /* overflowed: sacrifice the oldest scan */
        scan_free(pending_front(p));
        pending_pop(p);
        p->stats.dropped_no_imu++;
    }
    p->pending[(p->pend_head + p->pend_count) % PENDING_CAP] = *s;
    p->pend_count++;
}

/* ---- input ----------------------------------------------------------------------------- */
static void on_lidar(Pipeline *p, double rx_s, const uint8_t *payload, size_t len) {
    if (!decode_lidar_packet(payload, len, p->cfg.dist_unit, &p->pkt)) {
        p->stats.bad_pkts++;
        return;
    }
    p->stats.lidar_pkts++;
    double t_pkt = clocksync_to_local(&p->lidar_sync, p->pkt.ts_us, rx_s); /* packet time on the PC's clock */
    for (int i = 0; i < p->pkt.n; i++) p->times[i] = t_pkt + p->pkt.t_off_s[i]; /* each point's own time */
    lidar_to_base(p->pkt.pts, p->pkt.motor_rad, (size_t)p->pkt.n, DEG2RAD(p->cfg.zadjust_deg), p->base_pts);

    Scan scan;
    if (scan_assembler_add(&p->assembler, p->base_pts, p->times, p->pkt.motor_rad, (size_t)p->pkt.n, rx_s, &scan))
        pending_push(p, &scan);
}

static void on_imu(Pipeline *p, double rx_s, const uint8_t *payload, size_t len) {
    ImuSample s;
    if (!decode_imu_packet(payload, len, &s)) {
        p->stats.bad_pkts++;
        return;
    }
    p->stats.imu_pkts++;
    double t = clocksync_to_local(&p->imu_sync, s.t_us, rx_s) + p->cfg.imu_time_offset;
    int was_ready = p->imu.ready;
    imu_add_sample(&p->imu, t, s.accel, s.gyro_dps);
    if (p->imu.ready && !was_ready) say(p, "IMU calibrated (gyro bias + initial tilt); mapping can start");
}

/* ---- processing ------------------------------------------------------------------------ */
static void drain(Pipeline *p, int force) {
    const int use_imu = p->cfg.use_imu;
    while (p->pend_count > 0) {
        Scan *scan = pending_front(p);
        if (use_imu) {
            if (!p->imu.ready || scan->t_start < imu_first_time(&p->imu)) {
                scan_free(scan); /* no IMU history for this scan: it can never be used, skip it */
                pending_pop(p);
                p->stats.dropped_no_imu++;
                if (!p->warned_imu && p->stats.dropped_no_imu >= 5 && !p->imu.ready) {
                    say(p, "waiting for IMU data (hold the scanner still ~1 s)...");
                    p->warned_imu = 1;
                }
                continue;
            }
            int covered = imu_last_time(&p->imu) >= scan->t_end;
            int timed_out = (p->now - scan->rx_s) > p->cfg.imu_wait_s;
            if (!covered && !timed_out && !force) return; /* IMU samples for this scan are still in flight */
        }
        mapper_process(&p->mapper, scan, use_imu ? &p->imu : NULL, &p->last);
        p->has_last = 1;
        p->stats.scans++;
        scan_free(scan);
        pending_pop(p);
    }
}

void pipeline_feed(Pipeline *p, int stream, double rx_s, const uint8_t *payload, size_t len) {
    p->now = rx_s;
    if (stream == STREAM_LIDAR) on_lidar(p, rx_s, payload, len);
    else if (stream == STREAM_IMU) on_imu(p, rx_s, payload, len);
    drain(p, 0);
}

void pipeline_flush(Pipeline *p) { drain(p, 1); }

void pipeline_set_slam(Pipeline *p, int on) { mapper_set_slam(&p->mapper, on); }

PipelineHealth pipeline_health(const Pipeline *p) {
    if (p->mapper.n_scans == 0) return PIPE_WAITING;
    if (p->mapper.slam_enabled) {
        if (!mapper_initialized(&p->mapper)) return PIPE_STARTING;
        if (p->mapper.lost_streak >= 3) return PIPE_LOST;
    }
    return PIPE_OK;
}

/* ---- status ---------------------------------------------------------------------------- */
void pipeline_status_line(const Pipeline *p, char *buf, size_t size) {
    const PipelineStats *s = &p->stats;
    int n = snprintf(buf, size, "lidar %lu  imu %lu  scans %lu", s->lidar_pkts, s->imu_pkts, s->scans);
    if (n < 0 || (size_t)n >= size) return;
    if (p->has_last) {
        const Pose *T = &p->last.T;
        double yaw = RAD2DEG(atan2(T->R.m[3], T->R.m[0])); /* heading about z */
        n += snprintf(buf + n, size - (size_t)n, "  |  pos (%+.2f, %+.2f, %+.2f) m  yaw %+.1f deg  fit %.2f  %s",
                      T->t.x, T->t.y, T->t.z, yaw, p->last.fitness, p->last.ok ? "ok" : "LOST");
        if ((size_t)n >= size) return;
    }
    if (!p->mapper.slam_enabled) {
        n += snprintf(buf + n, size - (size_t)n, "  |  FIXED mode (SLAM off)");
        if ((size_t)n >= size) return;
    }
    if (p->mapper.slam_enabled && p->mapper.n_scans && !mapper_initialized(&p->mapper)) {
        n += snprintf(buf + n, size - (size_t)n,
                      "  |  INITIALIZING %.0f%% - keep the scanner still until the motor sweep completes",
                      100.0 * mapper_init_coverage(&p->mapper) / p->mapper.cfg.init_coverage);
        if ((size_t)n >= size) return;
    }
    if (p->mapper.lost_streak >= 3)
        snprintf(buf + n, size - (size_t)n, "  |  !! %d scans rejected in a row", p->mapper.lost_streak);
}
