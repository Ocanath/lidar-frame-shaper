/*
 * laz_dump - write a LAZ file from deterministic test points, plus the exact integer
 * coordinates it should contain, so tests/verify_laz.py can check the file with an independent
 * LAZ decoder (laspy + lazrs).
 *
 *   laz_dump COUNT PATTERN SEED out.laz out.bin
 *
 * PATTERN 0 = random walk with small steps (like a real scan: highly predictable)
 *         1 = uniform random over +-500 m (worst case for compression)
 *         2 = scan-like rings (sin/cos sweeps) with noise and occasional big jumps
 *         3 = extreme steps (stress the 32-bit corrector range)
 * out.bin is COUNT x (int32 x, y, z), little-endian, in millimetres.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "laz.h"

static unsigned long long rng_state;
static unsigned rnd(void) { /* xorshift64*: small, deterministic, good enough */
    rng_state ^= rng_state >> 12; rng_state ^= rng_state << 25; rng_state ^= rng_state >> 27;
    return (unsigned)((rng_state * 0x2545F4914F6CDD1DULL) >> 32);
}
static int rrange(int lo, int hi) { return lo + (int)(rnd() % (unsigned)(hi - lo + 1)); }

int main(int argc, char **argv) {
    if (argc != 6) { fprintf(stderr, "usage: laz_dump COUNT PATTERN SEED out.laz out.bin\n"); return 2; }
    size_t n = (size_t)atoll(argv[1]);
    int pattern = atoi(argv[2]);
    rng_state = 0x9E3779B97F4A7C15ULL ^ (unsigned long long)atoll(argv[3]);
    FILE *bin = fopen(argv[5], "wb");
    LazWriter *w = laz_open(argv[4], 0.001);
    if (!bin || !w) { fprintf(stderr, "cannot create output\n"); return 1; }
    int x = 0, y = 0, z = 0;
    for (size_t i = 0; i < n; i++) {
        switch (pattern) {
        case 0: x += rrange(-40, 40); y += rrange(-40, 40); z += rrange(-15, 15); break;
        case 1: x = rrange(-500000, 500000); y = rrange(-500000, 500000); z = rrange(-500000, 500000); break;
        case 2: {
            double a = (double)(i % 1800) * 2.0 * 3.14159265358979 / 1800.0, r = 4000.0 + 3000.0 * sin((double)i / 9000.0);
            x = (int)(r * cos(a)) + rrange(-3, 3);
            y = (int)(r * sin(a)) + rrange(-3, 3);
            z = (int)(1500.0 * sin(a * 16.0)) + (int)(i / 1800) * 7 + rrange(-3, 3);
            if (rnd() % 997 == 0) { x += rrange(-90000, 90000); y += rrange(-90000, 90000); z += rrange(-20000, 20000); }
            break; }
        default: {
            int big = 2000000000; /* mm: +-2000 km, near the int32 limit */
            x = (rnd() & 1) ? rrange(-big, big) : rrange(-3, 3);
            y = (rnd() & 1) ? rrange(-big, big) : rrange(-3, 3);
            z = (rnd() & 1) ? rrange(-big, big) : rrange(-3, 3);
            break; }
        }
        int32_t rec[3] = {x, y, z};
        fwrite(rec, sizeof rec[0], 3, bin);
        if (laz_add(w, x * 0.001, y * 0.001, z * 0.001) != 0) { fprintf(stderr, "laz_add failed at %zu\n", i); return 1; }
    }
    fclose(bin);
    if (laz_close(w) != 0) { fprintf(stderr, "laz_close failed\n"); return 1; }
    return 0;
}
