/* ex27_ring.c */
#include <stdio.h>

#define CAP 4

typedef struct { int items[CAP]; int head, count; } Ring;

static int ring_push(Ring *r, int v)
{
    if (r->count == CAP) return 0;                    /* full: refuse */
    r->items[(r->head + r->count) % CAP] = v;         /* just after the newest item, wrapping */
    r->count++;
    return 1;
}

static int ring_pop(Ring *r, int *out)
{
    if (r->count == 0) return 0;
    *out = r->items[r->head];
    r->head = (r->head + 1) % CAP;                    /* advance, wrapping */
    r->count--;
    return 1;
}

int main(void)
{
    Ring q = {0};
    int v;
    for (int i = 1; i <= 5; i++)
        printf("push %d: %s\n", i, ring_push(&q, i) ? "ok" : "full, dropped");
    ring_pop(&q, &v);  ring_pop(&q, &v);              /* head moves to slot 2 */
    ring_push(&q, 6);  ring_push(&q, 7);              /* these land in slots 0 and 1: wrapped */
    printf("slots: %d %d %d %d (head=%d)\n", q.items[0], q.items[1], q.items[2], q.items[3], q.head);
    while (ring_pop(&q, &v)) printf("pop %d\n", v);
    return 0;
}
