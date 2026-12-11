/* L4b_led_table.c - the project's REAL led_pattern(): what each LED does over one second.
 * Build: gcc -std=c11 -Wall -Wextra L4b_led_table.c ../../../src/buttons.c -I../../../src -lm */
#include <stdio.h>
#include "buttons.h"

static void row(const char *name, RecState rec, int slam)
{
    PanelState s = {rec, slam, 0, 0.0};
    printf("%-22s", name);
    for (int led = 0; led < 3; led++) {
        printf("  LED%d ", led + 1);
        for (int k = 0; k < 20; k++) {                       /* 20 samples, 50 ms apart = 1 second */
            unsigned bits = led_pattern(&s, 100.0 + k * 0.05);
            putchar((bits >> led) & 1u ? '#' : '.');
        }
    }
    putchar('\n');
}

int main(void)
{
    printf("# = lit, . = dark, one character per 50 ms\n");
    row("stopped, ready", REC_IDLE, 0);
    row("waiting (hold still)", REC_WAITING, 0);
    row("recording OK, SLAM on", REC_OK, 1);
    row("trouble", REC_TROUBLE, 1);
    row("saving a file", REC_SAVING, 0);
    return 0;
}
