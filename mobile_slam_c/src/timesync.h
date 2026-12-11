/*
 * timesync.h - map a remote device's clock onto this computer's clock.
 *
 * The LiDAR (microseconds since the top of the hour) and the IMU (microseconds since the Pi
 * program started) each run on their own clock. We use the local receive time of each datagram
 * to estimate the offset. Network/queueing delay only ever makes a packet look *later*, so we
 * track the smallest offset seen (the least-delayed packet) and let it leak upward very slowly
 * to follow clock drift. This is the same idea as the EMA sync in lidar-frame-shaper, but
 * biased to the low-latency packets.
 */
#ifndef TIMESYNC_H
#define TIMESYNC_H

#include <stdint.h>

typedef struct {
    int64_t wrap_us;   /* the remote counter wraps at this value (0 = it never wraps) */
    double leak;       /* how fast the offset estimate may rise (fraction of the gap per packet) */
    int64_t epoch;     /* how many times the counter has wrapped so far */
    int has_last;
    int64_t last;      /* previous raw remote timestamp, for wrap detection */
    int has_offset;
    double offset;     /* local_time = remote_time + offset */
} ClockSync;

void clocksync_init(ClockSync *cs, int64_t wrap_us, double leak);

/* Convert a remote timestamp to seconds on the local clock. */
double clocksync_to_local(ClockSync *cs, uint64_t remote_us, double rx_s);

#endif
