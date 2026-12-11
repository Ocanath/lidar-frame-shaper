/*
 * udp_sender - replay a recording over UDP in real time, to exercise the live mode without
 * hardware:
 *
 *     ./udp_sender sim.rec [ip=127.0.0.1] [lidar_port=9000] [imu_port=5005]
 *
 * Start `mobile_scan` first (so its sockets are listening), then run this.
 */
#include <stdio.h>
#include <stdlib.h>

#include "platform.h"
#include "recording.h"

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: %s file.rec [ip] [lidar_port] [imu_port]\n", argv[0]);
        return 2;
    }
    const char *ip = argc > 2 ? argv[2] : "127.0.0.1";
    int lidar_port = argc > 3 ? atoi(argv[3]) : 9000;
    int imu_port = argc > 4 ? atoi(argv[4]) : 5005;

    if (plat_net_init() != 0) return 1;
    RecReader *r = recreader_open(argv[1]);
    if (!r) { fprintf(stderr, "cannot open %s\n", argv[1]); return 1; }
    PlatSocket s = plat_udp_open_sender();
    if (s == PLAT_BAD_SOCKET) { fprintf(stderr, "cannot open a UDP socket\n"); return 1; }

    uint8_t payload[REC_MAX_PAYLOAD];
    int stream;
    double rx, rx0 = 0, t0 = 0;
    size_t len;
    long sent = 0;
    int first = 1;
    while (recreader_next(r, &stream, &rx, payload, &len)) {
        if (first) { rx0 = rx; t0 = plat_now_s(); first = 0; }
        while (plat_now_s() - t0 < rx - rx0) plat_sleep_ms(1); /* wait until this datagram is "due" */
        plat_udp_send(s, ip, stream == STREAM_LIDAR ? lidar_port : imu_port, payload, len);
        sent++;
    }
    printf("sent %ld datagrams\n", sent);
    recreader_close(r);
    plat_udp_close(s);
    return 0;
}
