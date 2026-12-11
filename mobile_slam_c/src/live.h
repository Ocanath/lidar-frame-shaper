/*
 * live.h - the live input: two UDP listener threads (LiDAR + IMU) feeding one queue.
 *
 * Each listener stamps a datagram with its arrival time the instant it arrives, in a thread that
 * does nothing else, so slow processing in the main thread cannot corrupt the timestamps the
 * clock sync relies on. The main thread pops datagrams from `queue` in arrival order.
 */
#ifndef LIVE_H
#define LIVE_H

#include "rxqueue.h"

typedef struct LiveInput LiveInput;

/* Start listening. Returns NULL if the threads could not be started. A port that cannot be
 * opened is reported later through live_failed(). */
LiveInput *live_start(int lidar_port, int imu_port);
RxQueue *live_queue(LiveInput *in);
/* 1 if a listener could not open its port (e.g. already in use). */
int live_failed(LiveInput *in);
/* Stop the threads and free everything. */
void live_stop(LiveInput *in);

#endif
