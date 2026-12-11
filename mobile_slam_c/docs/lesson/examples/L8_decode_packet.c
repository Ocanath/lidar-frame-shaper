/* L8_decode_packet.c - build a fake 1242-byte LiDAR packet by hand and decode it with the REAL decoder.
 * Build: gcc -std=c11 -Wall -Wextra L8_decode_packet.c ../../../src/packets.c ../../../src/slam_math.c -I../../../src -lm */
#include <stdio.h>
#include <string.h>
#include "packets.h"

static void put_u16(uint8_t *p, unsigned v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }

int main(void)
{
    static uint8_t pkt[LIDAR_PACKET_LEN];
    memset(pkt, 0, sizeof pkt);                          /* all distances 0 = "no return" */

    for (int b = 0; b < N_BLOCKS; b++) {                 /* every block needs the FF EE flag */
        pkt[b * BLOCK_LEN + 0] = 0xFF;
        pkt[b * BLOCK_LEN + 1] = 0xEE;
    }
    put_u16(pkt + 0 * BLOCK_LEN + 2, 0);                 /* block 0 azimuth 0.00 degrees  */
    put_u16(pkt + 1 * BLOCK_LEN + 2, 4000);              /* block 1 azimuth 40.00 degrees */

    /* block 0, channel 0: laser 0 (elevation -15 deg), first firing sequence, distance 1000 units */
    put_u16(pkt + 0 * BLOCK_LEN + 7 + 3 * 0, 1000);
    /* block 0, channel 17: laser 1 (elevation +1 deg), SECOND firing sequence, distance 500 units */
    put_u16(pkt + 0 * BLOCK_LEN + 7 + 3 * 17, 500);

    put_u16(pkt + FOOTER_OFFSET, 0x2345);                /* footer timestamp, low 16 bits (the rest are 0) */

    static LidarPacket out;
    int ok = decode_lidar_packet(pkt, sizeof pkt, DEFAULT_DIST_UNIT_M, &out);
    printf("decode returned %d: %d points, footer timestamp %lu us\n", ok, out.n, (unsigned long)out.ts_us);
    for (int i = 0; i < out.n; i++)
        printf("point %d: x=%+.4f y=%+.4f z=%+.4f m   fired %.1f us after the packet stamp\n", i, out.pts[i].x,
               out.pts[i].y, out.pts[i].z, out.t_off_s[i] * 1e6);

    printf("sizeof(LidarPacket) = %zu bytes (that is why it is declared static here, not on the stack)\n",
           sizeof(LidarPacket));
    printf("a packet one byte short: decode returned %d\n", decode_lidar_packet(pkt, sizeof pkt - 1, DEFAULT_DIST_UNIT_M, &out));
    return 0;
}
