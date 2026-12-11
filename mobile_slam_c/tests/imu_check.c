/* imu_check.c - bench test for the IMU stream, without running the LiDAR program.
 *
 * Listens for the 36-byte packets that bmi088_test sends, decodes them with the same decoder the
 * scanner uses, and reports whether the sensor looks healthy. Hold the board STILL while it runs.
 *
 *   terminal 1:  sudo ./bmi088_test 127.0.0.1 5005
 *   terminal 2:  ./build/imu_check [port=5005] [seconds=5]
 *
 * Stop mobile_scan (and its service) first: only one program can own UDP port 5005.
 * Exit code 0 = PASS, 1 = FAIL, 2 = no packets at all.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "imu.h"      /* GRAVITY */
#include "packets.h"
#include "platform.h"

typedef struct { double n, sum, sumsq; } Acc;

static void acc_add(Acc *a, double v) { a->n++; a->sum += v; a->sumsq += v * v; }
static double acc_mean(const Acc *a) { return a->n ? a->sum / a->n : 0; }
static double acc_std(const Acc *a)
{
    if (a->n < 2) return 0;
    double m = acc_mean(a), var = a->sumsq / a->n - m * m;
    return var > 0 ? sqrt(var) : 0;
}

int main(int argc, char **argv)
{
    int port = argc > 1 ? atoi(argv[1]) : 5005;
    double secs = argc > 2 ? atof(argv[2]) : 5.0;
    if (port <= 0 || port > 65535 || secs <= 0) { fprintf(stderr, "usage: imu_check [port] [seconds]\n"); return 1; }

    if (plat_net_init() != 0) { fprintf(stderr, "network init failed\n"); return 1; }
    PlatSocket s = plat_udp_listen(port, 1 << 20, 200);
    if (s == PLAT_BAD_SOCKET) {
        fprintf(stderr, "cannot listen on UDP port %d (is mobile_scan or another imu_check already running?)\n", port);
        return 1;
    }
    printf("listening on UDP %d for %.1f s... keep the board still\n", port, secs);

    Acc ax = {0}, ay = {0}, az = {0}, gx = {0}, gy = {0}, gz = {0}, mag = {0};
    long good = 0, bad_len = 0, nonfinite = 0, gaps = 0, all_zero = 0;
    uint32_t last_seq = 0;
    int have_seq = 0;
    uint64_t t_first = 0, t_last = 0;
    double t0 = plat_now_s();
    uint8_t buf[2048];

    while (plat_now_s() - t0 < secs) {
        int n = plat_udp_recv(s, buf, sizeof buf);
        if (n < 0) break;
        if (n == 0) continue;
        ImuSample m;
        if (!decode_imu_packet(buf, (size_t)n, &m)) { bad_len++; continue; }
        double v[6] = {m.accel.x, m.accel.y, m.accel.z, m.gyro_dps.x, m.gyro_dps.y, m.gyro_dps.z};
        int finite = 1;
        for (int i = 0; i < 6; i++) if (!isfinite(v[i])) finite = 0;
        if (!finite) { nonfinite++; continue; }
        if (have_seq && m.seq != last_seq + 1) gaps++;
        if (!good) t_first = m.t_us;
        t_last = m.t_us;
        last_seq = m.seq;
        have_seq = 1;
        good++;
        if (v[0] == 0 && v[1] == 0 && v[2] == 0 && v[3] == 0 && v[4] == 0 && v[5] == 0) all_zero++;
        acc_add(&ax, v[0]); acc_add(&ay, v[1]); acc_add(&az, v[2]);
        acc_add(&gx, v[3]); acc_add(&gy, v[4]); acc_add(&gz, v[5]);
        acc_add(&mag, sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));
    }
    plat_udp_close(s);

    if (good == 0) {
        printf("\nNO IMU PACKETS received (%ld wrong-size, %ld with NaN/inf).\n", bad_len, nonfinite);
        printf("Is bmi088_test running and sending to 127.0.0.1:%d? If it runs but sends nothing, the\n", port);
        printf("chip is not answering: re-check the SPI wiring and solder joints.\n");
        return 2;
    }

    double dur = (double)(t_last - t_first) * 1e-6;
    double rate = dur > 0 ? (double)(good - 1) / dur : 0;
    double gmean = sqrt(acc_mean(&gx) * acc_mean(&gx) + acc_mean(&gy) * acc_mean(&gy) + acc_mean(&gz) * acc_mean(&gz));

    printf("\npackets: %ld good, %ld wrong size, %ld non-finite, %ld sequence gaps, %ld all-zero\n", good, bad_len, nonfinite, gaps, all_zero);
    printf("rate:    %.1f Hz (from the sensor's own timestamps)\n", rate);
    printf("accel:   mean x %+7.3f  y %+7.3f  z %+7.3f m/s^2   |a| = %.3f (gravity = %.3f)\n", acc_mean(&ax), acc_mean(&ay), acc_mean(&az), acc_mean(&mag), GRAVITY);
    printf("         noise (std) x %.4f  y %.4f  z %.4f m/s^2\n", acc_std(&ax), acc_std(&ay), acc_std(&az));
    printf("gyro:    mean x %+7.3f  y %+7.3f  z %+7.3f deg/s   (offset when still = bias)\n", acc_mean(&gx), acc_mean(&gy), acc_mean(&gz));
    printf("         noise (std) x %.4f  y %.4f  z %.4f deg/s\n\n", acc_std(&gx), acc_std(&gy), acc_std(&gz));

    int fail = 0;
    #define CHECK(ok, msg) do { printf("  [%s] %s\n", (ok) ? "ok  " : "FAIL", msg); if (!(ok)) fail = 1; } while (0)
    CHECK(all_zero < good / 2, "data is not all zeros (all zeros = chip not answering)");
    CHECK(rate > 20, "sample rate above 20 Hz");
    CHECK(gaps <= good / 100, "fewer than 1% of packets lost");
    CHECK(fabs(acc_mean(&mag) - GRAVITY) < 0.8, "|accel| within 0.8 of 1 g (accelerometer works, scale is right)");
    CHECK(acc_std(&ax) > 0 || acc_std(&ay) > 0 || acc_std(&az) > 0, "accelerometer values change at all (a frozen value = stuck sensor)");
    CHECK(acc_std(&gx) > 0 || acc_std(&gy) > 0 || acc_std(&gz) > 0, "gyro values change at all");
    CHECK(gmean < 3.0, "gyro bias under 3 deg/s (the board was still; else it moved or gyro is faulty)");
    CHECK(acc_std(&ax) < 0.5 && acc_std(&ay) < 0.5 && acc_std(&az) < 0.5, "accel noise under 0.5 m/s^2 (a noisy joint or movement shows up here)");
    printf("\n%s\n", fail ? "RESULT: FAIL" : "RESULT: PASS");
    return fail;
}
