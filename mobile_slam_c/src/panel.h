/*
 * panel.h - the front panel as a background thread: polls the buttons, drives the LEDs.
 *
 * It runs in its own thread so a button press is noticed within ~10 ms even while the main
 * thread is busy in a slow scan registration or writing a file. The main thread talks to it
 * through atomic variables (no locks): it publishes the recording state and collects clicks.
 *
 * The hardware sits behind `PanelIo`, so the same logic runs on two back ends:
 *   gpio_io_open()  the real Raspberry Pi pins (gpio.c)
 *   sim_io_open()   a scripted fake, for testing on any machine (--sim-buttons)
 */
#ifndef PANEL_H
#define PANEL_H

#include <stddef.h>
#include <stdint.h>

#include "buttons.h"

typedef struct {
    int (*read)(void *ctx, int pressed[NUM_BUTTONS]);   /* 0 on success; pressed[i] = 1 if held */
    void (*write)(void *ctx, unsigned leds);            /* bits 0..2 = LED 1..3 */
    void (*close)(void *ctx);
    void *ctx;
} PanelIo;              /* read == NULL means "no back end" */

typedef struct Panel Panel;

/* Starts the thread. Takes ownership of `io` (closed by panel_stop). NULL on failure. */
Panel *panel_start(PanelIo io, double debounce_s, double hold_s);
/* Tell the panel what to show. Safe to call from any thread, as often as you like. */
void panel_set_state(Panel *p, RecState rec, int slam_on);
/* Clicks since the last call: BTN_EVENT_1 | BTN_EVENT_2 | BTN_EVENT_3. */
uint32_t panel_take_events(Panel *p);
/* 1 once all three buttons have been held long enough. */
int panel_shutdown_requested(Panel *p);
void panel_stop(Panel *p);

/* A scripted fake front panel. `script` is a comma-separated list of "<what>@<seconds>":
 *   1@3      click button 1 at t = 3 s (also 2@.. and 3@..)
 *   S@40     hold all three buttons at t = 40 s (the shutdown gesture)
 * Times are measured from when the panel starts. LED changes are printed to stdout.
 * Returns an io with read == NULL if the script cannot be parsed. */
PanelIo sim_io_open(const char *script, double hold_s);

#endif
