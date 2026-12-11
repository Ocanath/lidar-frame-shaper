/* sim_gen - write a simulated recording:  sim_gen out.rec [duration_s=14] [motor_dps=60] [seed=1] */
#include <stdio.h>
#include <stdlib.h>

#include "sim.h"

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: %s out.rec [duration_s=14] [motor_dps=60] [seed=1]\n", argv[0]);
        return 2;
    }
    double duration = argc > 2 ? atof(argv[2]) : 14.0;
    double motor_dps = argc > 3 ? atof(argv[3]) : SIM_MOTOR_DPS;
    unsigned seed = argc > 4 ? (unsigned)atoi(argv[4]) : 1u;
    long n = sim_write_recording(argv[1], duration, motor_dps, 0.002, seed);
    if (n < 0) { fprintf(stderr, "could not write %s\n", argv[1]); return 1; }
    printf("wrote %ld datagrams (%.1f s) to %s\n", n, duration, argv[1]);
    return 0;
}
