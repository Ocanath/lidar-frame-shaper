#include "rxqueue.h"

#include <string.h>

#include "slam_math.h"

void rxq_init(RxQueue *q, size_t capacity) {
    q->items = (RxItem *)xmalloc(capacity * sizeof(RxItem));
    q->cap = capacity;
    q->head = q->count = 0;
    q->dropped = 0;
    plat_mutex_init(&q->lock);
    plat_cond_init(&q->not_empty);
}

void rxq_destroy(RxQueue *q) {
    plat_cond_destroy(&q->not_empty);
    plat_mutex_destroy(&q->lock);
    free(q->items);
    q->items = NULL;
}

int rxq_push(RxQueue *q, int stream, double rx_s, const uint8_t *data, size_t len) {
    if (len > REC_MAX_PAYLOAD) return 0;
    plat_mutex_lock(&q->lock);
    if (q->count == q->cap) {          /* full: drop rather than block the socket */
        q->dropped++;
        plat_mutex_unlock(&q->lock);
        return 0;
    }
    RxItem *it = &q->items[(q->head + q->count) % q->cap];
    it->stream = stream;
    it->rx_s = rx_s;
    it->len = len;
    memcpy(it->data, data, len);
    q->count++;
    plat_cond_signal(&q->not_empty);   /* wake the consumer if it is sleeping */
    plat_mutex_unlock(&q->lock);
    return 1;
}

int rxq_pop(RxQueue *q, RxItem *out, int timeout_ms) {
    plat_mutex_lock(&q->lock);
    if (q->count == 0) plat_cond_wait_ms(&q->not_empty, &q->lock, timeout_ms);
    if (q->count == 0) {               /* timed out (or woke spuriously) with nothing to do */
        plat_mutex_unlock(&q->lock);
        return 0;
    }
    RxItem *it = &q->items[q->head];
    out->stream = it->stream;
    out->rx_s = it->rx_s;
    out->len = it->len;
    memcpy(out->data, it->data, it->len);
    q->head = (q->head + 1) % q->cap;
    q->count--;
    plat_mutex_unlock(&q->lock);
    return 1;
}
