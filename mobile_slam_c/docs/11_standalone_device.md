# 11: The stand-alone scanner (`buttons.c`, `panel.c`, `gpio.c`, `device.c`)

```
figure: device mode
```

## What problem this solves

Until now `mobile_scan` was run from a keyboard and stopped with Ctrl+C. Out in the field there is no keyboard and no Wi-Fi, so the scanner needs its own controls. The breakout board has **three push buttons and three LEDs** wired to the Pi's GPIO pins. This chapter explains the four files that turn them into a complete instrument:

| file | job | touches hardware? |
|---|---|---|
| `buttons.c` | decides what a stream of "pin is high / low" readings *means*: click, chord, shutdown hold. Also decides which LEDs to light | no |
| `panel.c` | a background thread that reads the pins every 10 ms and drives the LEDs | through `PanelIo` |
| `gpio.c` | the real pins, using the Linux GPIO device | yes |
| `device.c` | the recording sessions: start, stop, autosave, shutdown | no |

**Why split it like this?** `buttons.c` has no hardware calls at all, so it can be tested on a PC by feeding it fake readings with a fake clock. Only `gpio.c` needs a real Pi. When something is wrong on the Pi, you know the logic is already proven and only the pin layer is in question.

---

# Part A: `buttons.c`, turning noisy pins into clicks

## Three problems with a raw button

1. **Bounce.** When metal contacts meet they chatter for a few milliseconds: the pin reads 1, 0, 1, 0, 1 before settling. A naive program sees five presses.
2. **Clicks versus gestures.** Pressing all three buttons for shutdown means three fingers landing a few milliseconds apart. A naive program would see "button 1 pressed" first and start recording on the way to shutting down.
3. **Stuck or held buttons at power-up** must not count as a click.

```
figure: click versus chord
```

## The `Buttons` struct

`Buttons` (in `buttons.h`) remembers, for each of the three buttons, the last raw reading, when it last changed, and the **debounced** state (`down[]`). It also holds `chord` (a multi-finger gesture is in progress), `solo_candidate` (which single button is currently held), `all_down_since` (for the 3-second timer), and `events` (clicks waiting to be collected).

> **C lesson: bit masks, one bit per button.**
>
> The three clicks are packed into a single number, `events`, one bit each:
>
> ```c
> #define BTN_EVENT_1 0x1u   // binary 001
> #define BTN_EVENT_2 0x2u   // binary 010
> #define BTN_EVENT_3 0x4u   // binary 100
> ```
>
> `1u << i` means "a 1 shifted left by i places", so it is 001, 010 or 100 for i = 0, 1, 2. `events |= (1u << i)` **sets** bit i (`|` is bitwise OR); `events & BTN_EVENT_2` **tests** it (`&` is bitwise AND). One small integer can therefore carry any combination of three yes/no facts, and the panel thread can hand it to the main thread in one atomic step. The `u` suffix makes the constant *unsigned*, which keeps shifts well defined.

## `buttons_update`, line by line

```c
// buttons.c, lines 19-55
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
```

- **Lines starting at `if (!b->initialized)`.** The first reading is adopted as truth. If a button is already down, `chord` is set, so everything is ignored until *all* buttons have been released once. This is problem 3.
- **The debounce rule:** `if (r != b->raw[i]) { b->raw[i] = r; b->raw_since[i] = now; }` restarts a stopwatch whenever the raw reading changes. Only when it has stayed the same for `debounce_s` (30 ms) is the debounced `down[i]` allowed to change. Bounce is shorter than that, so it never gets through.
- **When a button goes down:** if it is the only one down and no chord is active, it becomes the `solo_candidate`. Otherwise a chord begins and no single-button click can come from this gesture.
- **When a button is released:** it produces a click **only if** it is still the solo candidate. This is why clicks happen on *release*: the program cannot know a press was a solo click until the finger lifts without anyone joining it.
- **Chord ends** when `count_down` is 0, so the next click works normally.
- **The shutdown timer** starts when all three are down at once and fires after `hold_s`. Let go of any one and `all_down` becomes 0, restarting the count.

> **C lesson: `static` functions and passing a struct by pointer.**
>
> `count_down` is declared `static int count_down(const Buttons *b)`. `static` on a function means "private to this file": no other file can call it, and the name cannot clash with a function elsewhere. `const Buttons *b` promises the function only *reads* the struct. Functions that change it take a plain `Buttons *b`, like `buttons_update`. Passing a **pointer** rather than the struct itself avoids copying the whole thing on every call, and lets the function modify the caller's original.

---

# Part B: the LEDs (`led_pattern`)

`led_pattern(state, now)` is a pure function: given the recording state and the time, it returns a 3-bit number saying which LEDs are on. Blinking is computed from the clock, not stored.

```c
// buttons.c, lines 73-76
static int blink(double now, double hz) {
    double ph = now * hz;
    return (ph - floor(ph)) < 0.5;
}
```

`now * hz` counts how many cycles have elapsed; subtracting `floor(...)` leaves the position inside the current cycle (0 up to 1); and the LED is on for the first half. So `blink(now, 2.0)` is a 2 Hz square wave, with no timer variable to keep in step.

```c
// buttons.c, lines 78-96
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
```

The order of the `if`s is the priority: *shutting down* beats *holding the buttons*, which beats the normal recording display. The `switch` over `s->rec` picks LED 1 or LED 2 patterns, and LED 3 is OR-ed on afterwards because it only reports SLAM and is independent of the rest.

| LED | pattern | meaning |
|---|---|---|
| 2 | solid | stopped, ready |
| 1 | slow blink (2 Hz) | recording, but not mapping yet: wait, hold still |
| 1 | solid | recording and mapping |
| 1 | fast flicker (8 Hz) | trouble: no LiDAR data, or SLAM has lost track |
| 2 | blinking (5 Hz) | **saving, do not cut power** |
| 3 | solid | SLAM on |
| all | flashing, faster as the hold continues | shutdown hold in progress |
| all | one at a time | shutting down |

---

# Part C: `panel.c`, the thread that never blocks

The main thread can be stuck for seconds inside a scan registration or a file write. If it also read the buttons, a press during that time would be missed. So `panel.c` runs the buttons and LEDs in **its own thread**, sampling every 10 ms.

> **C lesson: atomic variables, sharing data between threads without a lock.**
>
> Two threads reading and writing the same ordinary variable at the same time is a *data race*: results are undefined. The usual cure is a mutex (a lock), but a lock can make the panel thread wait while the main thread holds it, which is exactly what we must avoid. Instead, the shared values are **atomic**:
>
> ```c
> atomic_uint events;                       // in struct Panel
> atomic_fetch_or(&p->events, ev);          // panel thread: add new clicks
> uint32_t e = atomic_exchange(&p->events, 0u);   // main thread: take them all and reset to 0
> ```
>
> An atomic operation completes as one indivisible step, so no click can be lost between "read" and "clear". `atomic_exchange` is the key one here: it returns the old value *and* stores 0 in a single step. The same pattern carries the recording state in the other direction (`atomic_store` in the main thread, `atomic_load` in the panel thread), and the stop flag.

```c
// panel.c, lines 20-45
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
```

Each pass: read the pins, feed `buttons_update`, move any clicks into the atomic, compute the LED pattern, and **write the LEDs only if the pattern changed** (`last_leds`), then sleep 10 ms.

> **C lesson: a struct of function pointers (how to swap hardware for a fake).**
>
> ```c
> typedef struct {
>     int  (*read)(void *ctx, int pressed[NUM_BUTTONS]);
>     void (*write)(void *ctx, unsigned leds);
>     void (*close)(void *ctx);
>     void *ctx;
> } PanelIo;
> ```
>
> `PanelIo` bundles "how to read the buttons", "how to set the LEDs", "how to clean up" and a `void *ctx` that carries whatever private state each implementation needs. `panel_main` just calls `p->io.read(p->io.ctx, pressed)` and has no idea whether that talks to a real pin or to a script. `void *` means "a pointer to anything"; each implementation casts it back to its own struct (`GpioCtx *g = (GpioCtx *)c;`). This is the C way of getting what other languages call an *interface* or *virtual methods*.

`panel.c` also contains the **fake panel** (`sim_io_open`). Given a script like `1@3,3@10,S@40` it presses buttons at those times and prints LED changes. It goes through the same debounce and chord logic as real buttons, so a run with the fake panel exercises everything except the pin layer.

---

# Part D: `gpio.c`, the real pins

Linux exposes GPIO pins as character devices, `/dev/gpiochip0`, and so on. You open one, ask the kernel for a set of pins ("lines") with `ioctl`, and then read or write them. No library is needed, only the kernel header `linux/gpio.h`.

> **C lesson: file descriptors and `ioctl`.**
>
> On Linux almost everything is a file. `open()` returns a small integer, a **file descriptor**, which names the open file in every later call. `ioctl(fd, REQUEST, &data)` is the "other" operation: it sends a device-specific command with a struct of arguments. Here `GPIO_V2_GET_LINE_IOCTL` says "give me these pins, configured like this", and the kernel hands back a *new* descriptor that represents just those pins. Reading them is `ioctl(fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &values)`, where bit *i* of `values.bits` is pin *i* of your request. Errors come back as `-1` with the reason in `errno`, which `strerror(errno)` turns into words.

**Which chip?** The header's pins are on a different `gpiochipN` on different Pi models. `find_chip` asks each chip for its label and picks the one whose label says it is the Pi header controller (`rp1` on a Pi 5, `bcm2711` on a Pi 4, `bcm2835` on older ones), instead of guessing a number.

```c
// gpio.c, lines 65-73
static int gpio_read(void *c, int pressed[NUM_BUTTONS]) {
    GpioCtx *g = (GpioCtx *)c;
    struct gpio_v2_line_values v;
    memset(&v, 0, sizeof v);
    v.mask = (1u << NUM_BUTTONS) - 1;
    if (ioctl(g->in_fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) != 0) return -1;
    for (int i = 0; i < NUM_BUTTONS; i++) pressed[i] = ((v.bits >> i) & 1u) ? 0 : 1; /* pulled up: 0 = pressed */
    return 0;
}
```

Buttons connect their pin to ground when pressed, and the pin is configured with the **internal pull-up** (`GPIO_V2_LINE_FLAG_BIAS_PULL_UP`). So an unpressed button reads 1 and a pressed one reads 0, which is why the line above says `? 0 : 1`, "active low".

The pin numbers (BCM numbering, read from the KiCad netlist):

| function | header pin | GPIO |
|---|---|---|
| button 1 / 2 / 3 | 3, 11, 29 | 2, 17, 5 |
| LED 1 / 2 / 3 | 5, 13, 31 | 3, 27, 6 |

**Untested on hardware.** This file has not run on a real Pi. `tests/gpio_test.c` (`./build/gpio_test`) lights each LED in turn and then lights each LED while its button is held, so you can confirm the wiring in a minute.

---

# Part E: `device.c`, the sessions

## The state it keeps

`Dev` holds the panel and the live input, three yes/no flags (`recording`, `saving`, `slam_on`), and, while recording, the current session: its folder, the `Pipeline`, the raw `Recorder` and a few timers.

## The main loop

```c
// device.c, lines 265-330
    while (!g_stop) {
        if (live_failed(d.live)) { exit_code = 1; break; }

        uint32_t ev = panel_take_events(d.panel);
        if (ev & BTN_EVENT_1) {
            if (d.recording) say("button 1: already recording");
            else dev_start(&d);
        }
        if (ev & BTN_EVENT_2) {
            if (d.recording) dev_stop(&d, "button 2");
            else say("button 2: not recording");
        }
        if (ev & BTN_EVENT_3) {
            d.slam_on = !d.slam_on;
            if (d.recording) pipeline_set_slam(d.pipe, d.slam_on);
            say("button 3: SLAM %s (%s)%s", d.slam_on ? "ON" : "OFF", d.slam_on ? "mobile mode" : "fixed mode",
                d.recording ? "" : " - applies to the next recording");
            publish(&d);
        }
        if (panel_shutdown_requested(d.panel)) {
            say("all three buttons held: shutting down");
            dev_stop(&d, "shutdown");
            if (do_poweroff(o) != 0) { exit_code = 1; break; } /* exit non-zero: systemd restarts us, LEDs reset */
            if (o->dry_shutdown) { plat_sleep_ms(1500); break; }
            /* Keep the LED chase running until the OS takes us down (systemd sends SIGTERM). */
            for (int i = 0; i < 600 && !g_stop; i++) plat_sleep_ms(100);
            break;
        }

        if (rxq_pop(q, &item, 100)) {
            if (item.stream == STREAM_LIDAR) d.last_lidar_rx = item.rx_s;
            if (d.recording) {
                if (d.rec) recorder_write(d.rec, item.stream, item.rx_s, item.data, item.len);
                pipeline_feed(d.pipe, item.stream, item.rx_s, item.data, item.len);
            } /* not recording: the datagram is simply discarded */
        }

        if (d.recording) {
            double now = plat_now_s();
            if (now - d.t_last_sync >= 1.0) { recorder_sync(d.rec); d.t_last_sync = now; }
            if (now - d.t_last_status >= 1.0) {
                char status[512];
                pipeline_status_line(d.pipe, status, sizeof status);
                if (q->dropped) {
                    size_t n = strlen(status);
                    snprintf(status + n, sizeof status - n, "  |  dropped %lu", q->dropped);
                }
                say("%s", status);
                d.t_last_status = now;
            }
            if (o->save_every > 0 && now - d.t_last_save >= o->save_every) {
                save_session(&d);
                d.t_last_save = plat_now_s();
                d.autosaves++;
            }
            if (now - d.t_last_free >= 10.0) {
                double free_mb = plat_free_mb(d.root);
                if (free_mb >= 0 && free_mb < o->min_free_mb) {
                    say("disk nearly full (%.0f MB left): stopping the recording", free_mb);
                    dev_stop(&d, "disk full");
                    d.notice_until = plat_now_s() + 3.0;
                }
                d.t_last_free = plat_now_s();
            }
        }
        publish(&d);
```

Each trip around the loop:

1. **Handle clicks.** Button 1 calls `dev_start`, button 2 calls `dev_stop`, button 3 flips `slam_on` (and tells the pipeline immediately if a recording is running).
2. **Check for shutdown.** If the panel reports the three-button hold, stop and save any recording, then call `do_poweroff`.
3. **Take one datagram** from the queue. If recording, write it to `raw.rec` and feed the pipeline; otherwise throw it away.
4. **Housekeeping** once a second or so: flush the raw file to disk, print a status line, autosave every 60 s, check the disk has room.
5. **`publish`** the state to the panel thread so the LEDs match.

## Starting and stopping

```c
// device.c, lines 141-183
static void dev_start(Dev *d) {
    const DeviceOptions *o = d->o;
    mkdir_p(d->root);
    double free_mb = plat_free_mb(d->root);
    if (free_mb >= 0 && free_mb < o->min_free_mb) {
        char why[160];
        snprintf(why, sizeof why, "only %.0f MB free on the disk (need %.0f MB)", free_mb, o->min_free_mb);
        refuse(d, why);
        return;
    }

    char stamp[32];
    time_t now_t = time(NULL);
    struct tm *tm = localtime(&now_t);
    if (tm) strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", tm);
    else snprintf(stamp, sizeof stamp, "unknown_time");
    int made = 0;
    for (int i = 0; i < 100 && !made; i++) { /* never reuse a folder, even if the clock repeats */
        if (i == 0) snprintf(d->dir, sizeof d->dir, "%s/scan_%s", d->root, stamp);
        else snprintf(d->dir, sizeof d->dir, "%s/scan_%s_%d", d->root, stamp, i + 1);
        made = (plat_mkdir_new(d->dir) == 0);
    }
    if (!made) { refuse(d, "cannot create a session folder (disk read-only or full?)"); return; }

    char path[1200];
    snprintf(path, sizeof path, "%s/session.log", d->dir);
    g_logf = fopen(path, "a");

    d->rec = NULL;
    if (o->raw_record) {
        snprintf(path, sizeof path, "%s/raw.rec", d->dir);
        d->rec = recorder_open(path);
        if (!d->rec) say("warning: cannot create raw.rec - continuing without the raw recording");
    }
    d->pipe = pipeline_create(&o->pc, pipeline_log);
    pipeline_set_slam(d->pipe, d->slam_on);
    d->recording = 1;
    d->t_start = d->t_last_save = d->t_last_sync = d->t_last_free = d->t_last_status = plat_now_s();
    d->autosaves = 0;
    say("RECORDING STARTED -> %s   (SLAM %s)", d->dir, d->slam_on ? "ON, mobile mode" : "OFF, fixed mode");
    if (d->slam_on) say("hold the scanner still until the record LED stops blinking");
    publish(d);
}
```

`dev_start` first checks free disk space, then creates a *new* folder with `plat_mkdir_new`, which **fails if the folder already exists**. The loop that tries `_2`, `_3`, ... means an earlier recording can never be overwritten, even if the Pi's clock (it has no battery-backed clock) repeats a time.

```c
// device.c, lines 185-204
static void dev_stop(Dev *d, const char *why) {
    if (!d->recording) return;
    say("stopping recording (%s) - saving, do not cut the power...", why);
    d->saving = 1;
    publish(d);
    pipeline_flush(d->pipe);
    char status[512];
    pipeline_status_line(d->pipe, status, sizeof status);
    say("%s", status);
    if (d->rec) { recorder_close(d->rec); d->rec = NULL; }
    save_session(d);
    pipeline_destroy(d->pipe);
    d->pipe = NULL;
    say("RECORDING STOPPED  (%.0f s)", plat_now_s() - d->t_start);
    if (g_logf) { fclose(g_logf); g_logf = NULL; }
    plat_sync_all();
    d->recording = 0;
    d->saving = 0;
    publish(d);
}
```

`dev_stop` sets `saving` and publishes it **before** the slow work so LED 2 starts blinking at once, flushes the pipeline, closes the raw file, writes the map, and only then clears the flags.

## Saving safely

```c
// device.c, lines 116-134
static int save_session(const Dev *d) {
    PointCloud pc;
    pc_init(&pc);
    mapper_map_points(&d->pipe->mapper, &pc);
    if (pc.n == 0) {
        say("nothing mapped yet - no file written");
        pc_free(&pc);
        return 0;
    }
    char path[1200];
    int bad = 0;
    snprintf(path, sizeof path, "%s/map.laz", d->dir);
    if (save_laz(pc.p, pc.n, path) != 0) { say("ERROR: could not write %s", path); bad = 1; }
    snprintf(path, sizeof path, "%s/trajectory.tum", d->dir);
    if (save_trajectory_tum(d->pipe->mapper.traj, d->pipe->mapper.traj_n, path) != 0) bad = 1;
    if (!bad) say("saved %zu map points and %zu poses to %s", pc.n, d->pipe->mapper.traj_n, d->dir);
    pc_free(&pc);
    return bad ? -1 : 0;
}
```

`save_laz` (chapter 12) writes to `map.laz.tmp` first and then **renames** it over `map.laz`. Renaming is a single step the operating system does atomically, so a power cut during an autosave leaves the previous complete file, never half of a new one.

> **C lesson: signals and `volatile sig_atomic_t`.**
>
> `systemd` stops a service by sending `SIGTERM`; Ctrl+C sends `SIGINT`. A **signal handler** is a function the operating system calls at an arbitrary moment, interrupting whatever the program was doing, so it must do almost nothing. Ours only sets a flag:
>
> ```c
> static volatile sig_atomic_t g_stop = 0;
> static void on_signal(int sig) { (void)sig; g_stop = 1; }
> ```
>
> `sig_atomic_t` is the one integer type the C standard guarantees can be written safely from a handler, and `volatile` tells the compiler not to cache it in a register, because it can change behind the loop's back. The main loop checks `g_stop` each pass and then finishes properly (stops the recording and saves) instead of dying mid-write. `(void)sig;` silences the "unused parameter" warning.

## Powering off

```c
// device.c, lines 207-220
static int do_poweroff(const DeviceOptions *o) {
    if (o->dry_shutdown) { say("(dry run) would power off the Pi now"); return 0; }
#ifdef __linux__
    say("powering off");
    plat_sync_all();
    /* Works from a root service, or from a user service whose user has passwordless sudo (the Pi OS default). */
    int rc = system("systemctl poweroff || sudo -n systemctl poweroff || sudo -n shutdown -h now");
    if (rc != 0) say("ERROR: could not run the power-off command (rc=%d)", rc);
    return rc == 0 ? 0 : -1;
#else
    say("not running on Linux: would power off now");
    return 0;
#endif
}
```

On Linux it runs `systemctl poweroff`, falling back to `sudo -n systemctl poweroff` and then `sudo -n shutdown -h now` (`-n` means "never ask for a password"). If every attempt fails, `device_run` exits with an error so `systemd` restarts the program with fresh LEDs instead of leaving a dead scanner. On other systems, and with `--dry-run-shutdown`, it only prints.

---

# Part F: what was checked

| check | result |
|---|---|
| debounce, bounce, click, chord, hold, early release, stuck-at-boot (`test_buttons_click_chord_shutdown`) | pass |
| every LED pattern (`test_led_patterns`) | pass |
| SLAM on/off and mid-run switching on the simulator (`test_slam_off_freezes_pose`) | pass |
| full run against the simulator over UDP with scripted buttons | pass: start, toggle, stop, `map.laz`, shutdown (dry run) |
| replaying a session's `raw.rec` | reproduces the same 180,936-point map |
| **GPIO layer, systemd service, real power-off, Linux build** | **not run: no Pi available** |
