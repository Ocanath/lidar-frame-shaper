#include "timesync.h"

void clocksync_init(ClockSync *cs, int64_t wrap_us, double leak) {
    cs->wrap_us = wrap_us;
    cs->leak = leak;
    cs->epoch = 0;
    cs->has_last = 0;
    cs->last = 0;
    cs->has_offset = 0;
    cs->offset = 0.0;
}

double clocksync_to_local(ClockSync *cs, uint64_t remote_us, double rx_s) {
    int64_t remote = (int64_t)remote_us;

    if (cs->wrap_us) {
        double half = (double)cs->wrap_us / 2.0;
        int64_t epoch = cs->epoch;
        if (!cs->has_last) {
            cs->last = remote;
            cs->has_last = 1;
        } else {
            double d = (double)(remote - cs->last);
            if (d < -half) {            /* timestamp wrapped (top of the hour) */
                cs->epoch++;
                epoch = cs->epoch;
                cs->last = remote;
            } else if (d > half) {      /* late packet from just before the wrap */
                epoch = cs->epoch - 1;
            } else {
                cs->last = remote;
            }
        }
        remote += epoch * cs->wrap_us;  /* unwrap: make the counter keep counting past the wrap */
    }

    double remote_s = (double)remote * 1e-6; /* int64 -> double is exact below 2^53 us (285 years) */
    double raw = rx_s - remote_s;       /* offset implied by THIS packet (includes its delay) */
    if (!cs->has_offset || raw < cs->offset) {
        cs->offset = raw;               /* a less-delayed packet: trust it immediately */
        cs->has_offset = 1;
    } else {
        cs->offset += (raw - cs->offset) * cs->leak; /* otherwise creep upward very slowly */
    }
    return remote_s + cs->offset;
}
