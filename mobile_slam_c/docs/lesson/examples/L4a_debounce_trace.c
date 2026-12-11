/* L4a_debounce_trace.c - run the project's REAL buttons.c on a bouncy button press.
 * Build: gcc -std=c11 -Wall -Wextra L4a_debounce_trace.c ../../../src/buttons.c -I../../../src -lm */
#include <stdio.h>
#include "buttons.h"

int main(void)
{
    Buttons b;
    buttons_init(&b, 0.03, 3.0);        /* a reading must hold for 30 ms to count; 3 s shutdown hold */

    /* One reading of button 2 every 10 ms (1 = pressed). A real switch chatters when it closes
     * and again when it opens. Index i is the time i * 10 ms. */
    static const int level[] = {
        0, 0, 0, 0, 0,                      /*   0- 40 ms  untouched                       */
        1, 0, 1, 1, 1, 1, 1, 1, 1, 1,       /*  50-140 ms  pressed, with a bounce at 60 ms */
        1, 1, 1, 1, 1, 1,                   /* 150-200 ms  held                            */
        0, 1, 0, 0, 0, 0, 0, 0              /* 210-280 ms  released, with a bounce at 220  */
    };
    const int n = (int)(sizeof level / sizeof level[0]);

    printf("  ms  raw  down  event\n");
    int last_raw = -1, last_down = -1;
    for (int i = 0; i < n; i++) {
        int pressed[NUM_BUTTONS] = {0, level[i], 0};
        buttons_update(&b, i * 0.010, pressed);
        unsigned ev = buttons_take_events(&b);
        if (level[i] != last_raw || b.down[1] != last_down || ev) {      /* print only when something changes */
            printf("%4d   %d     %d    %s\n", i * 10, level[i], b.down[1], ev ? "<-- CLICK on button 2" : "");
            last_raw = level[i];
            last_down = b.down[1];
        }
    }
    return 0;
}
