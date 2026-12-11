/*
 * mobile_scan - assemble a 3D map from the LiDAR frame stream plus the IMU while the scanner moves.
 *
 *   live:    ./mobile_scan --lidar-port 9000 --imu-port 5005 --record walk.rec
 *   replay:  ./mobile_scan --replay walk.rec --out-dir out
 *
 * Live mode listens on two UDP ports:
 *   --lidar-port  the modified VLP-16 packets from lidar_frame_parser (point its forwarder
 *                 destination at this machine and this port)
 *   --imu-port    the packets from bmi088_test (run it as: ./bmi088_test <this-ip> 5005)
 *
 * Hold the scanner still for ~1 s when you start (the IMU calibrates), then move it. Press
 * Ctrl+C to stop; the map, trajectory and (with --record) the raw recording are saved.
 *
 *   stand-alone (on the Pi, no screen or network):   ./mobile_scan --device
 *     Buttons: 1 = start recording, 2 = stop, 3 = SLAM on/off, all three held = power off.
 *     Writes a LAZ map per recording. See device.h and the README.
 */
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "device.h"
#include "live.h"
#include "output.h"
#include "pipeline.h"
#include "platform.h"
#include "recording.h"
#include "rxqueue.h"

/* ---- command-line options ---------------------------------------------------------------- */
typedef struct {
    const char *replay;      /* NULL = live */
    const char *record;
    const char *out_dir;
    int lidar_port, imu_port;
    double duration;         /* live: stop after this many seconds (0 = until Ctrl+C) */
    double save_every;       /* live: autosave interval (0 = only at exit) */
    int device;              /* stand-alone scanner mode (buttons + LAZ), see device.h */
    int save_every_given, map_voxel_given;
    DeviceOptions dev;
    PipelineConfig pc;
} Options;

static void usage(const char *prog) {
    printf(
        "usage: %s [options]\n\n"
        "input (default is live):\n"
        "  --replay FILE         replay a recording instead of listening live\n"
        "  --lidar-port N        UDP port for LiDAR packets            (default 9000)\n"
        "  --imu-port N          UDP port for IMU packets              (default 5005)\n"
        "  --record FILE         also save the raw datagrams for later replay\n"
        "  --duration SEC        live: stop after SEC seconds (0 = until Ctrl+C)\n"
        "stand-alone scanner (on the Pi, buttons + LEDs, no screen needed):\n"
        "  --device              run as the stand-alone scanner: button 1 start, 2 stop, 3 SLAM on/off,\n"
        "                        all three held = power off. Each recording becomes a folder with map.laz.\n"
        "  --data-dir DIR        where recordings go (default ~/scans; point it at your hard drive)\n"
        "  --slam on|off         SLAM state at power-up (default on = mobile mode; off = fixed/tripod)\n"
        "  --no-raw              do not keep raw.rec (the replayable packet recording) in each folder\n"
        "  --hold-s S            seconds to hold all three buttons for power-off (default 3)\n"
        "  --min-free-mb MB      refuse to start / auto-stop below this free disk space (default 300)\n"
        "  --autostart           start recording at launch without a button press\n"
        "  --no-panel            do not use the GPIO buttons/LEDs (use with --autostart or --sim-buttons)\n"
        "  --sim-buttons SCRIPT  fake buttons for testing, e.g. \"1@5,3@20,2@40,S@50\" (click 1 at 5 s, ...)\n"
        "  --dry-run-shutdown    power-off only prints a message (testing)\n"
        "  --gpio-pins B1 B2 B3 L1 L2 L3   BCM pin numbers (default 2 17 5 / 3 27 6)\n"
        "  --gpiochip PATH       GPIO chip device (default: found automatically)\n"
        "output:\n"
        "  --out-dir DIR         where to write map.las/.laz/.ply/trajectory.tum (default scan_output)\n"
        "  --save-every SEC      live autosave interval, 0 = only at exit (default 30)\n"
        "geometry / calibration:\n"
        "  --dist-unit M         metres per LiDAR distance count (default 0.002; old viewer used 0.01)\n"
        "  --zadjust-deg D       same as `zadjust` in the viewer\n"
        "  --imu-rpy-deg R P Y   rotation from IMU axes to scanner base axes\n"
        "  --imu-time-offset S   add to IMU timestamps if the IMU lags/leads the LiDAR\n"
        "mapping:\n"
        "  --scan-period S       seconds of LiDAR data registered at once (default 0.5)\n"
        "  --voxel M             registration voxel size (default 0.15)\n"
        "  --map-voxel M         stored map voxel size (default 0.10)\n"
        "  --min-range M / --max-range M   range band kept (default 0.8 .. 30)\n"
        "  --min-fitness F       fraction of points that must match the map (default 0.30)\n"
        "  --tilt-gain G         gravity tilt correction per scan (default 0.10)\n"
        "  --target-radius M     radius of the local map used for matching (default 15)\n"
        "  --no-imu              LiDAR-only (no IMU prior, deskew or tilt)\n"
        "  --no-deskew\n",
        prog);
}

static void die(const char *fmt, const char *arg) {
    fprintf(stderr, fmt, arg);
    fprintf(stderr, "\n(use --help for the option list)\n");
    exit(2);
}

static double need_double(int argc, char **argv, int *i) {
    if (*i + 1 >= argc) die("option %s needs a value", argv[*i]);
    char *end;
    double v = strtod(argv[*i + 1], &end);
    if (end == argv[*i + 1] || *end != '\0') die("bad number: %s", argv[*i + 1]);
    (*i)++;
    return v;
}

static const char *need_string(int argc, char **argv, int *i) {
    if (*i + 1 >= argc) die("option %s needs a value", argv[*i]);
    return argv[++(*i)];
}

static void parse_args(int argc, char **argv, Options *o) {
    memset(o, 0, sizeof *o);
    o->out_dir = "scan_output";
    o->lidar_port = 9000;
    o->imu_port = 5005;
    o->save_every = 30.0;
    device_options_default(&o->dev);
    pipeline_config_default(&o->pc);
    o->pc.mapper.min_fitness = 0.30; /* the command-line default is stricter than the library default */
    MapperConfig *mc = &o->pc.mapper;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "--help") || !strcmp(a, "-h")) { usage(argv[0]); exit(0); }
        else if (!strcmp(a, "--replay")) o->replay = need_string(argc, argv, &i);
        else if (!strcmp(a, "--record")) o->record = need_string(argc, argv, &i);
        else if (!strcmp(a, "--out-dir")) o->out_dir = need_string(argc, argv, &i);
        else if (!strcmp(a, "--lidar-port")) o->lidar_port = (int)need_double(argc, argv, &i);
        else if (!strcmp(a, "--imu-port")) o->imu_port = (int)need_double(argc, argv, &i);
        else if (!strcmp(a, "--duration")) o->duration = need_double(argc, argv, &i);
        else if (!strcmp(a, "--save-every")) { o->save_every = need_double(argc, argv, &i); o->save_every_given = 1; }
        else if (!strcmp(a, "--device")) o->device = 1;
        else if (!strcmp(a, "--data-dir")) o->dev.data_dir = need_string(argc, argv, &i);
        else if (!strcmp(a, "--slam")) {
            const char *v = need_string(argc, argv, &i);
            if (!strcmp(v, "on")) o->dev.slam_on = 1;
            else if (!strcmp(v, "off")) o->dev.slam_on = 0;
            else die("--slam needs 'on' or 'off', got: %s", v);
        }
        else if (!strcmp(a, "--no-raw")) o->dev.raw_record = 0;
        else if (!strcmp(a, "--hold-s")) o->dev.hold_s = need_double(argc, argv, &i);
        else if (!strcmp(a, "--min-free-mb")) o->dev.min_free_mb = need_double(argc, argv, &i);
        else if (!strcmp(a, "--autostart")) o->dev.autostart = 1;
        else if (!strcmp(a, "--no-panel")) o->dev.use_panel = 0;
        else if (!strcmp(a, "--sim-buttons")) o->dev.sim_buttons = need_string(argc, argv, &i);
        else if (!strcmp(a, "--dry-run-shutdown")) o->dev.dry_shutdown = 1;
        else if (!strcmp(a, "--gpiochip")) o->dev.pins.chip_path = need_string(argc, argv, &i);
        else if (!strcmp(a, "--gpio-pins")) {
            for (int k = 0; k < NUM_BUTTONS; k++) o->dev.pins.button_gpio[k] = (int)need_double(argc, argv, &i);
            for (int k = 0; k < NUM_BUTTONS; k++) o->dev.pins.led_gpio[k] = (int)need_double(argc, argv, &i);
        }
        else if (!strcmp(a, "--dist-unit")) o->pc.dist_unit = need_double(argc, argv, &i);
        else if (!strcmp(a, "--zadjust-deg")) o->pc.zadjust_deg = need_double(argc, argv, &i);
        else if (!strcmp(a, "--imu-time-offset")) o->pc.imu_time_offset = need_double(argc, argv, &i);
        else if (!strcmp(a, "--imu-rpy-deg")) for (int k = 0; k < 3; k++) o->pc.imu_rpy_deg[k] = need_double(argc, argv, &i);
        else if (!strcmp(a, "--scan-period")) o->pc.scan_period = need_double(argc, argv, &i);
        else if (!strcmp(a, "--voxel")) mc->voxel_icp = need_double(argc, argv, &i);
        else if (!strcmp(a, "--map-voxel")) { mc->voxel_map = need_double(argc, argv, &i); o->map_voxel_given = 1; }
        else if (!strcmp(a, "--min-range")) mc->min_range = need_double(argc, argv, &i);
        else if (!strcmp(a, "--max-range")) mc->max_range = need_double(argc, argv, &i);
        else if (!strcmp(a, "--min-fitness")) mc->min_fitness = need_double(argc, argv, &i);
        else if (!strcmp(a, "--tilt-gain")) mc->tilt_gain = need_double(argc, argv, &i);
        else if (!strcmp(a, "--target-radius")) mc->target_radius = need_double(argc, argv, &i);
        else if (!strcmp(a, "--no-imu")) o->pc.use_imu = 0;
        else if (!strcmp(a, "--no-deskew")) mc->deskew = 0;
        else die("unknown option: %s", a);
    }
    if (o->device) {
        /* Device defaults differ from the command-line tool: a finer stored map (the LAZ is
         * built from it), and the UDP ports / autosave interval as given. */
        if (!o->map_voxel_given) mc->voxel_map = 0.05;
        if (o->save_every_given) o->dev.save_every = o->save_every;
        o->dev.lidar_port = o->lidar_port;
        o->dev.imu_port = o->imu_port;
    }
}

static void log_line(const char *msg) {
    puts(msg);
    fflush(stdout);
}

/* ---- replay ------------------------------------------------------------------------------ */
static int run_replay(const Options *o, Pipeline *pipe) {
    RecReader *r = recreader_open(o->replay);
    if (!r) {
        fprintf(stderr, "cannot open %s (missing, or not a recording written by this program)\n", o->replay);
        return -1;
    }
    uint8_t payload[REC_MAX_PAYLOAD];
    char status[512];
    int stream;
    double rx_s, last_print = 0.0;
    size_t len;
    int have_print = 0;
    while (recreader_next(r, &stream, &rx_s, payload, &len)) {
        pipeline_feed(pipe, stream, rx_s, payload, len);
        if (!have_print || rx_s - last_print >= 1.0) {
            pipeline_status_line(pipe, status, sizeof status);
            puts(status);
            last_print = rx_s;
            have_print = 1;
        }
    }
    recreader_close(r);
    pipeline_flush(pipe);
    pipeline_status_line(pipe, status, sizeof status);
    puts(status);
    return 0;
}

/* ---- live: two listener threads (producers, see live.c) + this thread (consumer) ----------------- */
static volatile sig_atomic_t g_interrupted = 0;
static void on_sigint(int sig) { (void)sig; g_interrupted = 1; }

static void run_live(const Options *o, Pipeline *pipe, Recorder *rec) {
    LiveInput *live = live_start(o->lidar_port, o->imu_port);
    if (!live) {
        fprintf(stderr, "could not start the listener threads\n");
        return;
    }
    RxQueue *queue = live_queue(live);
    printf("listening: LiDAR on UDP %d, IMU on UDP %d.  Ctrl+C to stop and save.\n", o->lidar_port, o->imu_port);

    signal(SIGINT, on_sigint);
    double started = plat_now_s(), last_print = started, last_save = started;
    char status[512];
    static RxItem item;
    while (!g_interrupted && !live_failed(live)) {
        if (o->duration > 0 && plat_now_s() - started >= o->duration) break;
        if (rxq_pop(queue, &item, 200)) {
            if (rec) recorder_write(rec, item.stream, item.rx_s, item.data, item.len);
            pipeline_feed(pipe, item.stream, item.rx_s, item.data, item.len);
        }
        double now = plat_now_s();
        if (now - last_print >= 1.0) {
            pipeline_status_line(pipe, status, sizeof status);
            if (queue->dropped) {
                size_t n = strlen(status);
                snprintf(status + n, sizeof status - n, "  |  dropped %lu", queue->dropped);
            }
            puts(status);
            fflush(stdout);
            last_print = now;
        }
        if (o->save_every > 0 && now - last_save >= o->save_every) {
            save_all(pipe, o->out_dir, log_line);
            last_save = now;
        }
    }
    if (g_interrupted) printf("\nstopping...\n");

    live_stop(live); /* joins the listener threads and frees the queue */
    pipeline_flush(pipe);
}

/* ---- main -------------------------------------------------------------------------------- */
int main(int argc, char **argv) {
    Options o;
    parse_args(argc, argv, &o);
    if (plat_net_init() != 0) { fprintf(stderr, "network start-up failed\n"); return 1; }
    if (o.device) {
        o.dev.pc = o.pc;
        return device_run(&o.dev);
    }

    Pipeline *pipe = pipeline_create(&o.pc, log_line);
    Recorder *rec = NULL;
    if (o.record && !o.replay) {
        rec = recorder_open(o.record);
        if (!rec) { fprintf(stderr, "cannot create %s\n", o.record); return 1; }
    }

    int rc = 0;
    if (o.replay) rc = run_replay(&o, pipe);
    else run_live(&o, pipe, rec);

    if (rec) {
        recorder_close(rec);
        printf("raw recording saved to %s\n", o.record);
    }
    if (rc == 0) save_all(pipe, o.out_dir, log_line);
    pipeline_destroy(pipe);
    return rc == 0 ? 0 : 1;
}
