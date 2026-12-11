/*
 * sim.h - synthetic scanner for testing without hardware.
 *
 * Ray-casts a furnished room from a moving scanner and emits datagrams in the *wire formats*
 * the real hardware produces (modified 1242-byte VLP-16 packets with motor angle, and 36-byte
 * IMU packets), with separate device clocks, a top-of-hour timestamp wrap, network latency
 * jitter, IMU noise and gyro bias. The geometry conventions are written out independently of
 * the mapper code so the test checks the pipeline end to end rather than one module against
 * itself.
 */
#ifndef SIM_H
#define SIM_H

#include "slam_math.h"

#define SIM_RX0 500.0     /* PC receive-clock origin (s) */
#define SIM_STILL_S 4.5   /* hold still this long (motor completes its start-up sweep), then move */
#define SIM_MOTOR_DPS 60.0

/* Ground-truth scanner pose at time t: position and orientation (base -> world). */
void sim_truth_pose(double t, Vec3 *pos, Quat *rot);

/* Simulate `duration` seconds and save the datagrams, ordered by arrival time, as a recording.
 * Returns the number of datagrams written, or -1 on error. */
long sim_write_recording(const char *path, double duration, double motor_dps, double dist_unit, unsigned seed);

#endif
