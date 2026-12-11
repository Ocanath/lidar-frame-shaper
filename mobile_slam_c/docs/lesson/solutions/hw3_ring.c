/* hw3_ring.c - SOLUTION 3
 * The project's queue drops the NEW item when full. For some data (a live status display) it is
 * better to throw away the OLDEST item instead. Write ring_push_overwrite().
 *   gcc -std=c11 -Wall -Wextra hw3_ring.c -o hw3 && ./hw3
 */
#include <stdio.h>

#define CAP 4
typedef struct { int items[CAP]; int head, count; unsigned long dropped; } Ring;

static int total, passed;
#define CHECK(cond) do { total++; if (cond) passed++; else printf("  FAIL line %d: %s\n", __LINE__, #cond); } while (0)

void ring_init(Ring *r) { r->head = r->count = 0; r->dropped = 0; }

int ring_pop(Ring *r, int *out)
{
    if (r->count == 0) return 0;
    *out = r->items[r->head];
    r->head = (r->head + 1) % CAP;
    r->count--;
    return 1;
}

/* Always stores v. If the ring was full, the OLDEST item is discarded to make room and
 * r->dropped goes up by one. Return 1 if nothing had to be discarded, 0 if something was. */
int ring_push_overwrite(Ring *r, int v)
{
    int clean = 1;
    if (r->count == CAP) {                       /* full: make room by discarding the oldest */
        r->head = (r->head + 1) % CAP;
        r->count--;
        r->dropped++;
        clean = 0;
    }
    r->items[(r->head + r->count) % CAP] = v;    /* same slot formula as the project's rxq_push */
    r->count++;
    return clean;
}

int main(void)
{
    Ring r;
    int v;
    ring_init(&r);
    for (int i = 1; i <= 4; i++) CHECK(ring_push_overwrite(&r, i) == 1);
    CHECK(r.count == 4 && r.dropped == 0);
    CHECK(ring_push_overwrite(&r, 5) == 0);             /* 1 is thrown away */
    CHECK(ring_push_overwrite(&r, 6) == 0);             /* 2 is thrown away */
    CHECK(r.count == 4 && r.dropped == 2);
    for (int want = 3; want <= 6; want++) {
        CHECK(ring_pop(&r, &v) == 1);
        CHECK(v == want);
    }
    CHECK(ring_pop(&r, &v) == 0);                       /* empty now */

    ring_push_overwrite(&r, 7);                         /* it must still work after wrapping around */
    ring_push_overwrite(&r, 8);
    CHECK(ring_pop(&r, &v) == 1 && v == 7);
    CHECK(ring_pop(&r, &v) == 1 && v == 8);

    if (passed == total) printf("ALL %d TESTS PASSED\n", total);
    else printf("%d of %d tests passed\n", passed, total);
    return passed == total ? 0 : 1;
}
