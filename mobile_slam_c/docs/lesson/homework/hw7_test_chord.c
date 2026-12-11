/* hw7_test_chord.c - HOMEWORK 7: write tests for the project's REAL buttons.c.
 * Tests 1 is done for you. Replace each "TODO" test with a real one, using the same helper.
 *   gcc -std=c11 -Wall -Wextra hw7_test_chord.c ../../src/buttons.c -I../../src -o hw7 -lm && ./hw7
 */
#include <stdio.h>
#include "buttons.h"

static int total, passed;
#define CHECK(cond) do { total++; if (cond) passed++; else printf("  FAIL line %d: %s\n", __LINE__, #cond); } while (0)

/* Feed the three button levels (1 = pressed) to buttons_update every 10 ms for 'dur' seconds. */
static void hold(Buttons *b, double *t, int p1, int p2, int p3, double dur)
{
    int pressed[NUM_BUTTONS] = {p1, p2, p3};
    for (double end = *t + dur; *t < end; *t += 0.01) buttons_update(b, *t, pressed);
}

int main(void)
{
    Buttons b;
    double t;

    /* Test 1 (done): a solo click is reported when the button is RELEASED. */
    buttons_init(&b, 0.03, 3.0); t = 0;
    hold(&b, &t, 0, 0, 0, 0.1);
    hold(&b, &t, 1, 0, 0, 0.3);
    CHECK(buttons_take_events(&b) == 0);                 /* still down: no click yet */
    hold(&b, &t, 0, 0, 0, 0.2);
    CHECK(buttons_take_events(&b) == BTN_EVENT_1);       /* released: click on button 1 */

    /* Test 2 (TODO): buttons 1 and 2 pressed together (a chord) produce NO click events at all,
     * even after release. Afterwards a normal solo click of button 3 works again. */
    CHECK(0 && "TODO test 2");

    /* Test 3 (TODO): a button that is already held when the program starts is not a click. */
    CHECK(0 && "TODO test 3");

    /* Test 4 (TODO): all three held for 2.5 s: shutdown NOT fired. Hold 1 s more: fired. */
    CHECK(0 && "TODO test 4");

    /* Test 5 (TODO): a 10 ms blip (one reading) of button 1 is shorter than the 30 ms debounce:
     * no event. */
    CHECK(0 && "TODO test 5");

    if (passed == total) printf("ALL %d TESTS PASSED\n", total);
    else printf("%d of %d tests passed\n", passed, total);
    return passed == total ? 0 : 1;
}
