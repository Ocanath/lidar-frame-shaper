/* hw10_s24.c - HOMEWORK 10 (challenge): read a signed 24-bit little-endian number.
 * packets.c does it with an if and a subtraction. Write rd_s24 so it works for ALL 24-bit
 * values, then (bonus) write a second version, rd_s24_shift, using only shifts.
 *   gcc -std=c11 -Wall -Wextra hw10_s24.c -o hw10 && ./hw10
 */
#include <stdint.h>
#include <stdio.h>

static int total, passed;
#define CHECK(cond) do { total++; if (cond) passed++; else printf("  FAIL line %d: %s\n", __LINE__, #cond); } while (0)

/* Bytes p[0] (lowest), p[1], p[2] (highest). Return the value as a signed 32-bit integer. */
int32_t rd_s24(const uint8_t *p)
{
    (void)p;
    return 0;   /* TODO */
}

/* Bonus: the same, using shifts only (no if). Hint: put the 24 bits at the TOP of a uint32_t,
 * then shift right. Shifting a negative signed value right is "implementation-defined" in C;
 * gcc, clang and MSVC all do an arithmetic shift (they copy the sign bit in). */
int32_t rd_s24_shift(const uint8_t *p)
{
    (void)p;
    return 0;   /* TODO (bonus) */
}

int main(void)
{
    static const struct { uint8_t b[3]; int32_t want; } cases[] = {
        {{0x00, 0x40, 0x00}, 16384},        /* the "+1.0 rad" example  */
        {{0x00, 0xC0, 0xFF}, -16384},       /* the "-1.0 rad" example  */
        {{0xFF, 0xFF, 0x7F}, 8388607},      /* largest positive        */
        {{0x00, 0x00, 0x80}, -8388608},     /* most negative           */
        {{0xFF, 0xFF, 0xFF}, -1},
        {{0x00, 0x00, 0x00}, 0},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        CHECK(rd_s24(cases[i].b) == cases[i].want);
        CHECK(rd_s24_shift(cases[i].b) == cases[i].want);
    }
    if (passed == total) printf("ALL %d TESTS PASSED\n", total);
    else printf("%d of %d tests passed (the bonus tests are the rd_s24_shift ones)\n", passed, total);
    return passed == total ? 0 : 1;
}
