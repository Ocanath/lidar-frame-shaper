/*
 * device.h - stand-alone scanner mode: runs on the Pi with no screen, no keyboard, no network.
 *
 *   Button 1  start recording        Button 2  stop recording        Button 3  SLAM on / off
 *   all three held ~3 s  ->  stop recording, then power the Pi off
 *
 * Each recording is a folder  <data-dir>/scan_YYYYMMDD_HHMMSS/  holding
 *   map.laz          the map, opens in CloudStation / CloudCompare / QGIS (rewritten every autosave)
 *   trajectory.tum   the scanner path
 *   raw.rec          every LiDAR + IMU packet as received (flushed every second); replay it with
 *                    `mobile_scan --replay raw.rec` to re-run the mapping with different settings
 *   session.log      what happened, with timestamps
 *
 * "SLAM on"  = mobile mode: the pose follows the scanner (scan matching + IMU).
 * "SLAM off" = fixed mode: the scanner is on a tripod; every scan is added at the same pose.
 * The button can be pressed while recording; the map is kept and just continues in the new mode.
 */
#ifndef DEVICE_H
#define DEVICE_H

#include "gpio.h"
#include "pipeline.h"

typedef struct {
    const char *data_dir;       /* NULL = $HOME/scans */
    int lidar_port, imu_port;
    double save_every;          /* seconds between autosaves of map.laz while recording (0 = only at stop) */
    double hold_s;              /* how long all three buttons must be held to power off */
    double min_free_mb;         /* refuse to start / auto-stop below this much free disk space */
    int raw_record;             /* also keep raw.rec */
    int slam_on;                /* SLAM state at power-up */
    int use_panel;              /* use the real GPIO buttons and LEDs */
    int autostart;              /* start recording immediately, without a button press (for testing) */
    int dry_shutdown;           /* a power-off request only prints a message */
    const char *sim_buttons;    /* scripted fake buttons for testing (see panel.h); NULL = none */
    GpioPins pins;
    PipelineConfig pc;
} DeviceOptions;

void device_options_default(DeviceOptions *o);
/* Runs until power-off is requested or SIGINT/SIGTERM arrives. Returns the process exit code. */
int device_run(const DeviceOptions *o);

#endif
