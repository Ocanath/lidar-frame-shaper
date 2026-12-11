/* dump_stages.c - run the real pipeline on a recording and export each stage's data as CSV,
 * so the flowchart PDF is drawn from real numbers.
 *   dump_stages in.rec outdir
 * Writes: scans.csv (base-frame points per 0.5 s scan), pkt0.csv (first packet, sensor frame),
 * imu.csv, traj.csv (estimated poses), map.csv (final map), truth.csv (simulator ground truth). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pipeline.h"
#include "sim.h"

int main(int argc, char **argv) {
    if (argc < 3) return 2;
    char path[512];
    RecReader *rr = recreader_open(argv[1]);
    if (!rr) { fprintf(stderr, "cannot open %s\n", argv[1]); return 1; }
    PipelineConfig cfg; pipeline_config_default(&cfg);
    Pipeline *p = pipeline_create(&cfg, NULL);

    snprintf(path, sizeof path, "%s/scans.csv", argv[2]); FILE *fs = fopen(path, "w");
    snprintf(path, sizeof path, "%s/pkt0.csv", argv[2]);  FILE *f0 = fopen(path, "w");
    snprintf(path, sizeof path, "%s/imu.csv", argv[2]);   FILE *fi = fopen(path, "w");
    fprintf(fs, "scan,x,y,z,t,motor\n"); fprintf(f0, "x,y,z,motor,t_off\n"); fprintf(fi, "rx,t_us,ax,ay,az,gx,gy,gz\n");

    ScanAssembler asmb; scan_assembler_init(&asmb, cfg.scan_period);
    uint8_t buf[REC_MAX_PAYLOAD]; size_t len; int stream; double rx; int scan_id = 0; long npk = 0; const long PK_N = 4500, PK_ROT = 76;
    snprintf(path, sizeof path, "%s/rot.csv", argv[2]); FILE *fr = fopen(path, "w"); fprintf(fr, "pkt,x,y,z\n");
    double base_t = 0; double prev_ts = -1, wrap = 0;
    static LidarPacket pk; static Vec3 bp[MAX_POINTS_PER_PACKET]; static double tt[MAX_POINTS_PER_PACKET];
    while (recreader_next(rr, &stream, &rx, buf, &len)) {
        pipeline_feed(p, stream, rx, buf, len);
        if (stream == STREAM_IMU) {
            ImuSample s;
            if (decode_imu_packet(buf, len, &s))
                fprintf(fi, "%.6f,%llu,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n", rx, (unsigned long long)s.t_us,
                        s.accel.x, s.accel.y, s.accel.z, s.gyro_dps.x, s.gyro_dps.y, s.gyro_dps.z);
        } else if (decode_lidar_packet(buf, len, cfg.dist_unit, &pk)) {
            if (npk == PK_N)
                for (int i = 0; i < pk.n; i++)
                    fprintf(f0, "%.4f,%.4f,%.4f,%.5f,%.7f\n", pk.pts[i].x, pk.pts[i].y, pk.pts[i].z, pk.motor_rad[i], pk.t_off_s[i]);
            if (npk >= PK_N && npk < PK_N + PK_ROT)
                for (int i = 0; i < pk.n; i++)
                    fprintf(fr, "%ld,%.4f,%.4f,%.4f\n", npk - PK_N, pk.pts[i].x, pk.pts[i].y, pk.pts[i].z);
            npk++;
            lidar_to_base(pk.pts, pk.motor_rad, (size_t)pk.n, DEG2RAD(cfg.zadjust_deg), bp);
            double ts = pk.ts_us * 1e-6;
            if (prev_ts >= 0 && ts < prev_ts - 1000) wrap += 3600.0;
            prev_ts = ts; ts += wrap;
            if (base_t == 0) base_t = ts;
            for (int i = 0; i < pk.n; i++) tt[i] = ts - base_t + pk.t_off_s[i];
            Scan sc;
            if (scan_assembler_add(&asmb, bp, tt, pk.motor_rad, (size_t)pk.n, rx, &sc)) {
                for (size_t i = 0; i < sc.n; i += 3)
                    fprintf(fs, "%d,%.4f,%.4f,%.4f,%.5f,%.5f\n", scan_id, sc.pts[i].x, sc.pts[i].y, sc.pts[i].z, sc.times[i], sc.motor[i]);
                scan_id++; scan_free(&sc);
            }
        }
    }
    pipeline_flush(p);
    fclose(fs); fclose(f0); fclose(fi); fclose(fr);

    snprintf(path, sizeof path, "%s/traj.csv", argv[2]); FILE *ft = fopen(path, "w");
    fprintf(ft, "t,x,y,z,ok,r0,r1,r2,r3,r4,r5,r6,r7,r8\n");
    for (size_t i = 0; i < p->mapper.traj_n; i++) {
        TrajEntry *e = &p->mapper.traj[i];
        fprintf(ft, "%.5f,%.5f,%.5f,%.5f,%d", e->t, e->T.t.x, e->T.t.y, e->T.t.z, e->ok);
        for (int k = 0; k < 9; k++) fprintf(ft, ",%.6f", e->T.R.m[k]);
        fprintf(ft, "\n");
    }
    fclose(ft);
    snprintf(path, sizeof path, "%s/map.csv", argv[2]); FILE *fm = fopen(path, "w");
    PointCloud pc; pc_init(&pc); mapper_map_points(&p->mapper, &pc);
    fprintf(fm, "x,y,z\n");
    for (size_t i = 0; i < pc.n; i++) fprintf(fm, "%.3f,%.3f,%.3f\n", pc.p[i].x, pc.p[i].y, pc.p[i].z);
    fclose(fm);
    snprintf(path, sizeof path, "%s/truth.csv", argv[2]); FILE *fT = fopen(path, "w");
    fprintf(fT, "t,x,y,z\n");
    for (double t = 0; t < 14.0; t += 0.1) { Vec3 ps; Quat q; sim_truth_pose(t, &ps, &q); fprintf(fT, "%.3f,%.4f,%.4f,%.4f\n", t, ps.x, ps.y, ps.z); }
    fclose(fT);
    printf("scans dumped %d, trajectory %zu, map points %zu\n", scan_id, p->mapper.traj_n, pc.n);
    return 0;
}
