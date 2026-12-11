/* L7_clock_wrap.c - the project's REAL clocksync across the LiDAR clock's once-an-hour wrap.
 * Build: gcc -std=c11 -Wall -Wextra L7_clock_wrap.c ../../../src/timesync.c -I../../../src */
#include <stdio.h>
#include "timesync.h"

int main(void)
{
    ClockSync cs;
    clocksync_init(&cs, 3600000000LL, 2e-4);   /* the LiDAR counter wraps at 3,600,000,000 us (one hour) */

    /* remote = the timestamp in the packet (us since the top of the hour)
     * rx     = when our Pi received it (seconds on its own clock)
     * These packets arrive 1 ms apart with no delay, straddling the wrap.                           */
    static const struct { long long remote_us; double rx_s; const char *note; } pkt[] = {
        {3599998000LL, 1000.000, ""},
        {3599999000LL, 1000.001, ""},
        {0LL,          1000.002, "<- the counter wrapped to 0"},
        {3599999500LL, 1000.0025, "<- a LATE packet from just before the wrap"},
        {1000LL,       1000.003, ""},
    };

    printf("%12s  %9s  %12s  %s\n", "remote (us)", "rx (s)", "local (s)", "naive local (no unwrap)");
    double first_offset = 0;
    for (int i = 0; i < 5; i++) {
        double local = clocksync_to_local(&cs, (uint64_t)pkt[i].remote_us, pkt[i].rx_s);
        if (i == 0) first_offset = local - pkt[i].remote_us * 1e-6;
        double naive = pkt[i].remote_us * 1e-6 + first_offset;
        printf("%12lld  %9.4f  %12.4f  %12.4f  %s\n", pkt[i].remote_us, pkt[i].rx_s, local, naive, pkt[i].note);
    }
    return 0;
}
