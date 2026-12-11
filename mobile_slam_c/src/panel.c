#include "panel.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "platform.h"

struct Panel {
    PanelIo io;
    Buttons buttons;
    PlatThread thread;
    atomic_int stop;
    atomic_int rec, slam_on;
    atomic_uint events;
    atomic_int shutdown;
};

static void panel_main(void *arg) {
    Panel *p = (Panel *)arg;
    unsigned last_leds = 0xFFu; /* force the first write */
    while (!atomic_load(&p->stop)) {
        double now = plat_now_s();
        int pressed[NUM_BUTTONS] = {0, 0, 0};
        if (p->io.read(p->io.ctx, pressed) == 0) {
            buttons_update(&p->buttons, now, pressed);
            uint32_t ev = buttons_take_events(&p->buttons);
            if (ev) atomic_fetch_or(&p->events, ev);
            if (buttons_shutdown_fired(&p->buttons)) atomic_store(&p->shutdown, 1);
        }
        PanelState st;
        st.rec = (RecState)atomic_load(&p->rec);
        st.slam_on = atomic_load(&p->slam_on);
        st.shutting_down = buttons_shutdown_fired(&p->buttons);
        st.hold_progress = buttons_hold_progress(&p->buttons, now);
        unsigned leds = led_pattern(&st, now);
        if (leds != last_leds) {
            p->io.write(p->io.ctx, leds);
            last_leds = leds;
        }
        plat_sleep_ms(10);
    }
    p->io.write(p->io.ctx, 0);
}

Panel *panel_start(PanelIo io, double debounce_s, double hold_s) {
    if (!io.read || !io.write) return NULL;
    Panel *p = (Panel *)calloc(1, sizeof *p);
    if (!p) return NULL;
    p->io = io;
    buttons_init(&p->buttons, debounce_s, hold_s);
    atomic_init(&p->stop, 0);
    atomic_init(&p->rec, REC_IDLE);
    atomic_init(&p->slam_on, 0);
    atomic_init(&p->events, 0);
    atomic_init(&p->shutdown, 0);
    if (plat_thread_start(&p->thread, panel_main, p) != 0) {
        if (io.close) io.close(io.ctx);
        free(p);
        return NULL;
    }
    return p;
}

void panel_set_state(Panel *p, RecState rec, int slam_on) {
    if (!p) return;
    atomic_store(&p->rec, (int)rec);
    atomic_store(&p->slam_on, slam_on ? 1 : 0);
}

uint32_t panel_take_events(Panel *p) { return p ? atomic_exchange(&p->events, 0u) : 0u; }
int panel_shutdown_requested(Panel *p) { return p ? atomic_load(&p->shutdown) : 0; }

void panel_stop(Panel *p) {
    if (!p) return;
    atomic_store(&p->stop, 1);
    plat_thread_join(&p->thread);
    if (p->io.close) p->io.close(p->io.ctx);
    free(p);
}

/* ---- scripted fake panel ----------------------------------------------------------------- */
#define SIM_MAX_EVENTS 64
#define SIM_CLICK_S 0.25

typedef struct {
    double t0;              /* start of the script on the plat_now_s() clock */
    int n;
    struct { double t, dur; unsigned mask; } ev[SIM_MAX_EVENTS];
} SimCtx;

static int sim_read(void *ctx, int pressed[NUM_BUTTONS]) {
    SimCtx *s = (SimCtx *)ctx;
    double t = plat_now_s() - s->t0;
    for (int i = 0; i < NUM_BUTTONS; i++) pressed[i] = 0;
    for (int k = 0; k < s->n; k++)
        if (t >= s->ev[k].t && t < s->ev[k].t + s->ev[k].dur)
            for (int i = 0; i < NUM_BUTTONS; i++) if (s->ev[k].mask & (1u << i)) pressed[i] = 1;
    return 0;
}

static void sim_write(void *ctx, unsigned leds) {
    SimCtx *s = (SimCtx *)ctx;
    printf("[panel t=%6.2f] LED1(rec)=%s LED2(stop)=%s LED3(slam)=%s\n", plat_now_s() - s->t0,
           (leds & 1) ? "ON " : "off", (leds & 2) ? "ON " : "off", (leds & 4) ? "ON " : "off");
    fflush(stdout);
}

static void sim_close(void *ctx) { free(ctx); }

PanelIo sim_io_open(const char *script, double hold_s) {
    PanelIo none = {NULL, NULL, NULL, NULL};
    SimCtx *s = (SimCtx *)calloc(1, sizeof *s);
    if (!s) return none;
    const char *p = script;
    while (*p) {
        char what = *p++;
        if (*p++ != '@') { free(s); return none; }
        char *end;
        double t = strtod(p, &end);
        if (end == p || s->n >= SIM_MAX_EVENTS) { free(s); return none; }
        p = end;
        if (what >= '1' && what <= '3') {
            s->ev[s->n].mask = 1u << (what - '1');
            s->ev[s->n].dur = SIM_CLICK_S;
        } else if (what == 'S' || what == 's') {
            s->ev[s->n].mask = 0x7u;
            s->ev[s->n].dur = hold_s + 2.0;
        } else { free(s); return none; }
        s->ev[s->n].t = t;
        s->n++;
        if (*p == ',') p++;
        else if (*p) { free(s); return none; }
    }
    s->t0 = plat_now_s();
    PanelIo io = {sim_read, sim_write, sim_close, s};
    return io;
}
