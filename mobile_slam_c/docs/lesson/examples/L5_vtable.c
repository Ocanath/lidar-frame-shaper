/* L5_vtable.c - one piece of logic, two different "hardware" back ends, chosen at run time.
 * This is the idea behind PanelIo in panel.h: a struct of function pointers + a context pointer. */
#include <stdio.h>

typedef struct {
    int  (*read)(void *ctx, int pressed[3]);      /* fill pressed[], return 0 on success */
    void (*write)(void *ctx, unsigned leds);      /* show these LEDs                     */
    void *ctx;                                    /* private data for THIS back end      */
} Io;

/* ---- back end 1: a scripted fake (like sim_io_open in panel.c) ---- */
typedef struct { int step; } FakeCtx;
static int fake_read(void *c, int pressed[3])
{
    FakeCtx *f = (FakeCtx *)c;
    pressed[0] = (f->step == 1);                  /* "button 1 is held during step 1 only" */
    pressed[1] = pressed[2] = 0;
    f->step++;
    return 0;
}
static void fake_write(void *c, unsigned leds) { (void)c; printf("  [fake]  LEDs = %u\n", leds); }

/* ---- back end 2: pretend GPIO pins, pulled up so 0 means pressed (like gpio.c) ---- */
typedef struct { unsigned pins; } PinCtx;
static int pin_read(void *c, int pressed[3])
{
    PinCtx *p = (PinCtx *)c;
    for (int i = 0; i < 3; i++) pressed[i] = ((p->pins >> i) & 1u) ? 0 : 1;
    return 0;
}
static void pin_write(void *c, unsigned leds) { (void)c; printf("  [pins]  drive GPIO outputs 0b%u%u%u\n", (leds >> 2) & 1, (leds >> 1) & 1, leds & 1); }

/* ---- the logic: knows NOTHING about which back end it is talking to ---- */
static void light_pressed_buttons(Io io)
{
    int pressed[3];
    if (io.read(io.ctx, pressed) != 0) { puts("  read failed"); return; }
    unsigned leds = 0;
    for (int i = 0; i < 3; i++) if (pressed[i]) leds |= 1u << i;
    io.write(io.ctx, leds);
}

int main(void)
{
    FakeCtx f = {0};
    Io fake = {fake_read, fake_write, &f};
    puts("fake back end, 3 steps:");
    for (int i = 0; i < 3; i++) light_pressed_buttons(fake);

    PinCtx p = {0x5};                             /* pin levels 101: button 2 is down */
    Io pins = {pin_read, pin_write, &p};
    puts("pin back end, pins = 101:");
    light_pressed_buttons(pins);
    return 0;
}
