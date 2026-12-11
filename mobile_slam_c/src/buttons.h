/*
 * buttons.h - the front-panel logic: three push buttons in, three LEDs out.
 *
 * Pure logic with NO hardware access, so it can be tested on a PC with a fake clock; gpio.c
 * feeds it real pin readings on the Pi.
 *
 *   Button 1  start recording        Button 2  stop recording        Button 3  toggle SLAM
 *   All three held for `hold_s` seconds  ->  shut the Pi down
 *
 * Presses are reported when the button is RELEASED, and only for a "solo" press. If a second
 * button goes down while the first is still held, the whole gesture is treated as a chord and
 * produces no single-button events. That is what stops the shutdown gesture (three fingers
 * landing a few milliseconds apart) from also starting, stopping and toggling things on the
 * way. Switch contacts bounce, so a reading must stay the same for `debounce_s` before it
 * counts.
 */
#ifndef BUTTONS_H
#define BUTTONS_H

#include <stdint.h>

#define NUM_BUTTONS 3

#define BTN_EVENT_1 0x1u /* button 1 clicked */
#define BTN_EVENT_2 0x2u
#define BTN_EVENT_3 0x4u

typedef struct {
    double debounce_s, hold_s;
    int raw[NUM_BUTTONS];            /* last raw reading */
    double raw_since[NUM_BUTTONS];   /* when the raw reading last changed */
    int down[NUM_BUTTONS];           /* debounced state: 1 = pressed */
    int initialized;
    int chord;                       /* a multi-button gesture is in progress: no clicks until all are up */
    int solo_candidate;              /* index of the single button currently held, or -1 */
    double all_down_since;           /* when all three became pressed (valid while all_down) */
    int all_down;
    int shutdown_fired;
    uint32_t events;                 /* clicks waiting to be collected */
} Buttons;

void buttons_init(Buttons *b, double debounce_s, double hold_s);
/* Feed one reading of the three pins (1 = pressed) taken at time `now` (seconds). */
void buttons_update(Buttons *b, double now, const int pressed[NUM_BUTTONS]);
/* Returns and clears the pending click events (BTN_EVENT_* bits). */
uint32_t buttons_take_events(Buttons *b);
/* 1 once the all-three hold has completed (stays 1). */
int buttons_shutdown_fired(const Buttons *b);
/* 0..1: how far through the shutdown hold we are (0 when not all three are down). */
double buttons_hold_progress(const Buttons *b, double now);

/* ---- LED patterns ----------------------------------------------------------------------- */
typedef enum {
    REC_IDLE = 0,       /* not recording */
    REC_WAITING,        /* recording started, waiting for IMU / first scans / hold-still phase */
    REC_OK,             /* recording and mapping normally */
    REC_TROUBLE,        /* recording but no data arriving, or SLAM has lost track */
    REC_SAVING          /* writing the file: do not cut power */
} RecState;

typedef struct {
    RecState rec;
    int slam_on;
    int shutting_down;   /* shutdown has been triggered */
    double hold_progress;
} PanelState;

/* Which of the three LEDs should be lit at time `now`, as bits 0..2. */
unsigned led_pattern(const PanelState *s, double now);

#endif
