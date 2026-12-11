/* hw2_bits.c - SOLUTION 2
 *   gcc -std=c11 -Wall -Wextra hw2_bits.c -o hw2 -lm && ./hw2
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

static int total, passed;
#define CHECK(cond) do { total++; if (cond) passed++; else printf("  FAIL line %d: %s\n", __LINE__, #cond); } while (0)

/* The GPIO chip gives the three button pins as bits 0..2 of 'pins'. The pins are pulled UP, so
 * a bit that is 0 means "pressed". Return a mask where bit i is 1 if button i is pressed.
 * Ignore every bit above bit 2.                                                              */
unsigned pins_to_pressed_mask(uint32_t pins)
{
    return (~pins) & 0x7u;                 /* invert (0 = pressed becomes 1), keep bits 0..2 */
}

/* How many of the three buttons are down? (Count the set bits among bits 0..2 of mask.) */
int count_pressed(unsigned mask)
{
    int n = 0;
    for (int i = 0; i < 3; i++) n += (mask >> i) & 1u;   /* the same loop as count_down() in buttons.c */
    return n;
}

/* The shutdown "chase": 4 steps per second, cycling LED1 -> LED2 -> LED3 -> LED1 ...
 * Return the LED mask (bit 0 = LED 1). At now = 0.0 s that is 1, at 0.25 s it is 2, ...
 * (Look at led_pattern() in buttons.c for how the project does it.)                           */
unsigned shutdown_chase_led(double now)
{
    int step = (int)floor(now * 4.0) % 3;  /* 0, 1, 2, 0, 1, 2, ... */
    return 1u << step;
}

int main(void)
{
    CHECK(pins_to_pressed_mask(0x7) == 0x0);
    CHECK(pins_to_pressed_mask(0x5) == 0x2);
    CHECK(pins_to_pressed_mask(0x0) == 0x7);
    CHECK(pins_to_pressed_mask(0x6) == 0x1);
    CHECK(pins_to_pressed_mask(0xFFFFFFF8u | 0x5u) == 0x2);   /* high bits must be ignored */

    CHECK(count_pressed(0x0) == 0);
    CHECK(count_pressed(0x1) == 1);
    CHECK(count_pressed(0x5) == 2);
    CHECK(count_pressed(0x7) == 3);
    CHECK(count_pressed(0xF8) == 0);                          /* only bits 0..2 count */

    CHECK(shutdown_chase_led(0.00) == 1);
    CHECK(shutdown_chase_led(0.25) == 2);
    CHECK(shutdown_chase_led(0.50) == 4);
    CHECK(shutdown_chase_led(0.75) == 1);
    CHECK(shutdown_chase_led(1.00) == 2);

    if (passed == total) printf("ALL %d TESTS PASSED\n", total);
    else printf("%d of %d tests passed\n", passed, total);
    return passed == total ? 0 : 1;
}
