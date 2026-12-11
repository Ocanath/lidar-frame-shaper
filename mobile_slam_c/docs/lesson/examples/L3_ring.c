/* L3_ring.c - the receive queue: a ring buffer that DROPS when full, and how big it needs to be */
#include <stdint.h>
#include <stdio.h>

#define CAP 4
typedef struct { int items[CAP]; int head, count; unsigned long dropped; } Queue;

static int push(Queue *q, int v)
{
    if (q->count == CAP) { q->dropped++; return 0; }   /* full: drop the NEW item, never block */
    q->items[(q->head + q->count) % CAP] = v;
    q->count++;
    return 1;
}
static int pop(Queue *q, int *out)
{
    if (q->count == 0) return 0;
    *out = q->items[q->head];
    q->head = (q->head + 1) % CAP;
    q->count--;
    return 1;
}

/* Same layout as RxItem in rxqueue.h (the payload array is REC_MAX_PAYLOAD = 2048 bytes). */
typedef struct { int stream; double rx_s; size_t len; uint8_t data[2048]; } RxItem;

int main(void)
{
    puts("--- part A: producer pushes 3 per tick, consumer pops 1 per tick, capacity 4");
    Queue q = {{0}, 0, 0, 0};
    int next = 1, v;
    for (int tick = 1; tick <= 4; tick++) {
        printf("tick %d: ", tick);
        for (int k = 0; k < 3; k++, next++)
            printf("push %d %s   ", next, push(&q, next) ? "ok" : "DROPPED");
        pop(&q, &v);
        printf("| popped %d, left %d, dropped so far %lu\n", v, q.count, q.dropped);
    }

    puts("\n--- part B: how long can the real queue (8192 items) absorb a stall?");
    const double seq_us = 55.296;                      /* one firing sequence (from packets.h) */
    const double block_us = 2.0 * seq_us;              /* a block = 2 sequences */
    const double pkt_s = 12 * block_us * 1e-6;         /* a packet = 12 blocks */
    const double pps = 1.0 / pkt_s;
    printf("one LiDAR packet covers %.1f us  ->  %.1f packets/second\n", pkt_s * 1e6, pps);
    printf("payload rate: %.1f packets/s x 1242 bytes = %.0f bytes/s\n", pps, pps * 1242);
    printf("queue of 8192 items holds %.2f seconds of LiDAR before it starts dropping\n", 8192 / pps);
    printf("sizeof(RxItem) = %zu bytes, so the queue costs %zu bytes (%.1f MiB) of RAM\n",
           sizeof(RxItem), 8192 * sizeof(RxItem), 8192.0 * sizeof(RxItem) / (1024.0 * 1024.0));
    return 0;
}
