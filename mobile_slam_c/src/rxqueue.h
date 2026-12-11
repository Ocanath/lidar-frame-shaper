/*
 * rxqueue.h - a thread-safe bounded FIFO of received datagrams (the producer-consumer queue).
 *
 * Two listener threads (producers) push datagrams as they arrive; the main thread (consumer)
 * pops them in arrival order. It is a RING BUFFER: a fixed array with a `head` (next item to
 * pop) and a `count`; pushing writes at (head + count) modulo the capacity. A mutex makes the
 * push/pop operations atomic, and a condition variable lets the consumer sleep until data
 * arrives instead of spinning.
 */
#ifndef RXQUEUE_H
#define RXQUEUE_H

#include <stdint.h>

#include "platform.h"
#include "recording.h"

typedef struct {
    int stream;
    double rx_s;
    size_t len;
    uint8_t data[REC_MAX_PAYLOAD];
} RxItem;

typedef struct {
    RxItem *items;
    size_t cap, head, count;
    unsigned long dropped;      /* pushes refused because the queue was full */
    PlatMutex lock;
    PlatCond not_empty;
} RxQueue;

void rxq_init(RxQueue *q, size_t capacity);
void rxq_destroy(RxQueue *q);

/* Producer side: returns 1 if queued, 0 if the queue was full (the datagram is dropped). */
int rxq_push(RxQueue *q, int stream, double rx_s, const uint8_t *data, size_t len);

/* Consumer side: wait up to timeout_ms for an item. Returns 1 and fills *out, or 0 on timeout. */
int rxq_pop(RxQueue *q, RxItem *out, int timeout_ms);

#endif
