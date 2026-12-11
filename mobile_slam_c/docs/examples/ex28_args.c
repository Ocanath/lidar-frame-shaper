/* ex28_args.c */
/* args: --voxel 0.25 --no-imu */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv)
{
    double voxel = 0.15;
    int use_imu = 1;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--voxel") == 0 && i + 1 < argc) {
            char *end;
            voxel = strtod(argv[++i], &end);        /* end is set to the first character NOT used */
            if (*end != '\0') { fprintf(stderr, "not a number: %s\n", argv[i]); return 2; }
        } else if (strcmp(argv[i], "--no-imu") == 0) {
            use_imu = 0;
        } else {
            fprintf(stderr, "unknown option %s\n", argv[i]);
            return 2;
        }
    }
    printf("voxel = %.2f, use_imu = %d (argc = %d)\n", voxel, use_imu, argc);
    return 0;
}
