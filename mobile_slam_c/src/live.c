#include "live.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>

#include "platform.h"

typedef struct {
    int port, stream, rcvbuf;
    RxQueue *queue;
    atomic_int *stop;
    atomic_int *failed;
} ListenerArgs;

struct LiveInput {
    RxQueue queue;
    atomic_int stop, failed;
    ListenerArgs lidar, imu;
    PlatThread t_lidar, t_imu;
};

static void listener_main(void *arg) {
    ListenerArgs *a = (ListenerArgs *)arg;
    PlatSocket s = plat_udp_listen(a->port, a->rcvbuf, 200); /* 200 ms timeout so we notice `stop` */
    if (s == PLAT_BAD_SOCKET) {
        fprintf(stderr, "cannot listen on UDP port %d (already in use?)\n", a->port);
        atomic_store(a->failed, 1);
        return;
    }
    uint8_t buf[REC_MAX_PAYLOAD];
    while (!atomic_load(a->stop)) {
        int n = plat_udp_recv(s, buf, sizeof buf);
        if (n < 0) break;
        if (n == 0) continue; /* timeout: loop around and re-check `stop` */
        /* Stamp the arrival time HERE, in the thread that does nothing else, so processing
         * delays in the main thread cannot corrupt the timestamps the clock sync relies on. */
        rxq_push(a->queue, a->stream, plat_now_s(), buf, (size_t)n);
    }
    plat_udp_close(s);
}

LiveInput *live_start(int lidar_port, int imu_port) {
    LiveInput *in = (LiveInput *)calloc(1, sizeof *in);
    if (!in) return NULL;
    rxq_init(&in->queue, 8192);
    atomic_init(&in->stop, 0);
    atomic_init(&in->failed, 0);
    in->lidar = (ListenerArgs){lidar_port, STREAM_LIDAR, 4 << 20, &in->queue, &in->stop, &in->failed};
    in->imu = (ListenerArgs){imu_port, STREAM_IMU, 1 << 20, &in->queue, &in->stop, &in->failed};
    if (plat_thread_start(&in->t_lidar, listener_main, &in->lidar) != 0) {
        rxq_destroy(&in->queue);
        free(in);
        return NULL;
    }
    if (plat_thread_start(&in->t_imu, listener_main, &in->imu) != 0) {
        atomic_store(&in->stop, 1);
        plat_thread_join(&in->t_lidar);
        rxq_destroy(&in->queue);
        free(in);
        return NULL;
    }
    return in;
}

RxQueue *live_queue(LiveInput *in) { return &in->queue; }
int live_failed(LiveInput *in) { return atomic_load(&in->failed); }

void live_stop(LiveInput *in) {
    if (!in) return;
    atomic_store(&in->stop, 1);
    plat_thread_join(&in->t_lidar);
    plat_thread_join(&in->t_imu);
    rxq_destroy(&in->queue);
    free(in);
}
