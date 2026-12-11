#include "buttons.h"

#include <math.h>
#include <string.h>

void buttons_init(Buttons *b, double debounce_s, double hold_s) {
    memset(b, 0, sizeof *b);
    b->debounce_s = debounce_s;
    b->hold_s = hold_s;
    b->solo_candidate = -1;
}

static int count_down(const Buttons *b) {
    int n = 0;
    for (int i = 0; i < NUM_BUTTONS; i++) n += b->down[i];
    return n;
}

void buttons_update(Buttons *b, double now, const int pressed[NUM_BUTTONS]) {
    if (!b->initialized) { /* adopt the first reading as truth: a button already down at boot is not a click */
        for (int i = 0; i < NUM_BUTTONS; i++) {
            b->raw[i] = b->down[i] = pressed[i] ? 1 : 0;
            b->raw_since[i] = now;
        }
        if (count_down(b) > 0) b->chord = 1; /* ignore everything until all buttons have been released */
        b->initialized = 1;
        return;
    }

    for (int i = 0; i < NUM_BUTTONS; i++) {
        int r = pressed[i] ? 1 : 0;
        if (r != b->raw[i]) { b->raw[i] = r; b->raw_since[i] = now; }
        if (r != b->down[i] && now - b->raw_since[i] >= b->debounce_s) {
            b->down[i] = r;
            if (r) { /* a button just went down */
                int n = count_down(b);
                if (n == 1 && !b->chord) b->solo_candidate = i;
                else { b->chord = 1; b->solo_candidate = -1; }
            } else { /* a button was just released */
                if (!b->chord && b->solo_candidate == i) b->events |= (1u << i);
                b->solo_candidate = -1;
            }
        }
    }

    int n = count_down(b);
    if (n == 0) b->chord = 0; /* everything released: back to normal */

    if (n == NUM_BUTTONS) {
        if (!b->all_down) { b->all_down = 1; b->all_down_since = now; }
        if (!b->shutdown_fired && now - b->all_down_since >= b->hold_s) b->shutdown_fired = 1;
    } else {
        b->all_down = 0;
    }
}

uint32_t buttons_take_events(Buttons *b) {
    uint32_t e = b->events;
    b->events = 0;
    return e;
}

int buttons_shutdown_fired(const Buttons *b) { return b->shutdown_fired; }

double buttons_hold_progress(const Buttons *b, double now) {
    if (b->shutdown_fired) return 1.0;
    if (!b->all_down) return 0.0;
    double p = (now - b->all_down_since) / b->hold_s;
    return p < 0 ? 0 : (p > 1 ? 1 : p);
}

/* Square wave: on for the first half of each period. */
static int blink(double now, double hz) {
    double ph = now * hz;
    return (ph - floor(ph)) < 0.5;
}

unsigned led_pattern(const PanelState *s, double now) {
    unsigned led = 0;
    if (s->shutting_down) { /* a slow chase: 1 -> 2 -> 3 -> 1 ... until the power drops */
        int step = (int)floor(now * 4.0) % 3;
        return 1u << step;
    }
    if (s->hold_progress > 0.15) { /* holding all three: all LEDs flash, faster as the deadline nears */
        return blink(now, 3.0 + 7.0 * s->hold_progress) ? 0x7u : 0x0u;
    }
    switch (s->rec) {
    case REC_IDLE:     led |= 0x2u; break;                           /* LED 2: stopped, ready */
    case REC_WAITING:  if (blink(now, 2.0)) led |= 0x1u; break;      /* LED 1 slow blink: starting up, hold still */
    case REC_OK:       led |= 0x1u; break;                           /* LED 1 solid: recording */
    case REC_TROUBLE:  if (blink(now, 8.0)) led |= 0x1u; break;      /* LED 1 fast flicker: no data / lost */
    case REC_SAVING:   if (blink(now, 5.0)) led |= 0x2u; break;      /* LED 2 blinking: saving, do not cut power */
    }
    if (s->slam_on) led |= 0x4u;                                      /* LED 3: SLAM enabled (mobile mode) */
    return led;
}
