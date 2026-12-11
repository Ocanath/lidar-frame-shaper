/* ex22_pack.c */
#include <stdio.h>
#include <stdint.h>
#include <math.h>

#define BITS 21
#define MASK ((1LL << BITS) - 1)          /* 21 ones: 0x1FFFFF */
#define OFFSET (1LL << (BITS - 1))        /* 2^20: makes negative cube numbers positive */

static int64_t pack(double x, double y, double z, double size)
{
    int64_t ix = (int64_t)floor(x / size) + OFFSET;
    int64_t iy = (int64_t)floor(y / size) + OFFSET;
    int64_t iz = (int64_t)floor(z / size) + OFFSET;
    return (ix & MASK) | ((iy & MASK) << BITS) | ((iz & MASK) << (2 * BITS));
}

static void unpack(int64_t key, int64_t *ix, int64_t *iy, int64_t *iz)
{
    *ix = (key & MASK) - OFFSET;
    *iy = ((key >> BITS) & MASK) - OFFSET;
    *iz = ((key >> (2 * BITS)) & MASK) - OFFSET;
}

int main(void)
{
    int64_t key = pack(0.37, -1.25, 2.05, 0.1);
    int64_t a, b, c;
    unpack(key, &a, &b, &c);
    printf("cube numbers: %lld %lld %lld\n", (long long)a, (long long)b, (long long)c);
    printf("key is %s\n", key >= 0 ? "non-negative" : "negative");
    return 0;
}
