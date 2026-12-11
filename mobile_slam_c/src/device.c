#include "device.h"

#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "laz.h"
#include "live.h"
#include "output.h"
#include "panel.h"
#include "platform.h"
#include "recording.h"

void device_options_default(DeviceOptions *o) {
    memset(o, 0, sizeof *o);
    o->lidar_port = 9000;
    o->imu_port = 5005;
    o->save_every = 60.0;
    o->hold_s = 3.0;
    o->min_free_mb = 300.0;
    o->raw_record = 1;
    o->slam_on = 1;
    o->use_panel = 1;
    gpio_default_pins(&o->pins);
    pipeline_config_default(&o->pc);
}

/* ---- logging: stdout (journalctl on the Pi) and, while recording, session.log ------------------ */
static FILE *g_logf = NULL;
static double g_t0 = 0.0;

static void say(const char *fmt, ...) {
    char msg[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof msg, fmt, ap);
    va_end(ap);
    char line[1100];
    snprintf(line, sizeof line, "[%8.1f] %s", plat_now_s() - g_t0, msg);
    puts(line);
    fflush(stdout);
    if (g_logf) {
        fprintf(g_logf, "%s\n", line);
        fflush(g_logf);
    }
}

static void pipeline_log(const char *msg) { say("%s", msg); }

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int sig) { (void)sig; g_stop = 1; }

/* ---- paths ------------------------------------------------------------------------------- */
static void mkdir_p(const char *path) {
    char tmp[1024];
    snprintf(tmp, sizeof tmp, "%s", path);
    for (char *p = tmp + 1; *p; p++) {
        if (*p == '/' || *p == '\\') {
            char c = *p;
            *p = '\0';
            plat_mkdir(tmp); /* errors (already exists, drive letter, ...) are fine: the final mkdir is checked */
            *p = c;
        }
    }
    plat_mkdir(tmp);
}

static void default_data_dir(char *out, size_t size) {
    const char *home = getenv("HOME");
    if (!home || !*home) home = getenv("USERPROFILE");
    if (home && *home) snprintf(out, size, "%s/scans", home);
    else snprintf(out, size, "scans");
}

/* ---- one recording session --------------------------------------------------------------- */
typedef struct {
    const DeviceOptions *o;
    char root[1024];
    LiveInput *live;
    Panel *panel;

    int recording, saving, slam_on;
    double notice_until;        /* show the "trouble" pattern until this time (e.g. start refused) */
    double last_lidar_rx;

    /* the current session */
    char dir[1100];
    Pipeline *pipe;
    Recorder *rec;
    double t_start, t_last_save, t_last_sync, t_last_free, t_last_status;
    unsigned long autosaves;
} Dev;

static void publish(Dev *d) {
    RecState r;
    double now = plat_now_s();
    if (d->saving) r = REC_SAVING;
    else if (!d->recording) r = (now < d->notice_until) ? REC_TROUBLE : REC_IDLE;
    else {
        double last = d->last_lidar_rx > d->t_start ? d->last_lidar_rx : d->t_start;
        if (now - last > 3.0) r = REC_TROUBLE; /* the LiDAR stream has gone quiet */
        else switch (pipeline_health(d->pipe)) {
            case PIPE_WAITING:
            case PIPE_STARTING: r = REC_WAITING; break;
            case PIPE_OK: r = REC_OK; break;
            default: r = REC_TROUBLE; break;
        }
    }
    panel_set_state(d->panel, r, d->slam_on);
}

/* Write map.laz (atomically) and trajectory.tum. */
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

static void refuse(Dev *d, const char *why) {
    say("cannot start recording: %s", why);
    d->notice_until = plat_now_s() + 1.5;
}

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

/* Returns 0 if the power-off command was accepted. */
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

int device_run(const DeviceOptions *o) {
    Dev d;
    memset(&d, 0, sizeof d);
    d.o = o;
    d.slam_on = o->slam_on;
    g_t0 = plat_now_s();
    if (o->data_dir) snprintf(d.root, sizeof d.root, "%s", o->data_dir);
    else default_data_dir(d.root, sizeof d.root);
    mkdir_p(d.root);

    /* front panel */
    PanelIo io = {NULL, NULL, NULL, NULL};
    char err[300] = "";
    if (o->sim_buttons) {
        io = sim_io_open(o->sim_buttons, o->hold_s);
        if (!io.read) snprintf(err, sizeof err, "cannot parse --sim-buttons \"%s\" (expected e.g. 1@3,3@8,2@20,S@30)", o->sim_buttons);
    } else if (o->use_panel) {
        io = gpio_io_open(&o->pins, err, sizeof err);
    }
    if ((o->sim_buttons || o->use_panel) && !io.read) {
        fprintf(stderr, "front panel unavailable: %s\n", err);
        return 1;
    }
    if (io.read) {
        d.panel = panel_start(io, 0.03, o->hold_s);
        if (!d.panel) { fprintf(stderr, "could not start the front-panel thread\n"); return 1; }
    }

    d.live = live_start(o->lidar_port, o->imu_port);
    if (!d.live) { fprintf(stderr, "could not start the network listeners\n"); panel_stop(d.panel); return 1; }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    say("scanner ready: data folder %s, SLAM %s, %s", d.root, d.slam_on ? "ON" : "OFF",
        d.panel ? "front panel active" : "no front panel (use --autostart)");
    say("button 1 = start, button 2 = stop, button 3 = SLAM on/off, all three held %.0f s = power off", o->hold_s);
    if (o->autostart) dev_start(&d);
    publish(&d);

    RxQueue *q = live_queue(d.live);
    static RxItem item; /* large: keep it off the stack */
    int exit_code = 0;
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
    }

    if (g_stop) say("signal received: finishing up");
    dev_stop(&d, "program exit");
    live_stop(d.live);
    panel_stop(d.panel);
    if (g_logf) { fclose(g_logf); g_logf = NULL; }
    return exit_code;
}
