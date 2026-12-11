#include "output.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "laz.h"
#include "platform.h"

/* Little-endian writers: put a number into a byte buffer, lowest byte first. */
static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_f64(uint8_t *p, double d) {
    uint64_t b;
    memcpy(&b, &d, 8);
    for (int i = 0; i < 8; i++) p[i] = (uint8_t)(b >> (8 * i));
}
static void put_f32(uint8_t *p, float f) {
    uint32_t b;
    memcpy(&b, &f, 4);
    put_u32(p, b);
}

/* ---- LAS 1.2 --------------------------------------------------------------------------- */
#define LAS_HEADER_SIZE 227
#define LAS_RECORD_SIZE 20 /* point data record format 0 */

int save_las(const Vec3 *pts, size_t n, const char *path) {
    if (n == 0) return -1;
    Vec3 mn = pts[0], mx = pts[0];
    for (size_t i = 1; i < n; i++) {
        if (pts[i].x < mn.x) mn.x = pts[i].x;
        if (pts[i].y < mn.y) mn.y = pts[i].y;
        if (pts[i].z < mn.z) mn.z = pts[i].z;
        if (pts[i].x > mx.x) mx.x = pts[i].x;
        if (pts[i].y > mx.y) mx.y = pts[i].y;
        if (pts[i].z > mx.z) mx.z = pts[i].z;
    }

    FILE *f = fopen(path, "wb");
    if (!f) return -1;

    /* The header is a fixed 227-byte layout. Fields we do not use stay zero. */
    uint8_t h[LAS_HEADER_SIZE];
    memset(h, 0, sizeof h);
    memcpy(h, "LASF", 4);                                     /* file signature */
    h[24] = 1; h[25] = 2;                                     /* version 1.2 */
    memcpy(h + 26, "mobile_slam_c", 13);                      /* system identifier */
    memcpy(h + 58, "mobile_slam_c", 13);                      /* generating software */
    time_t now = time(NULL);
    struct tm *tm = gmtime(&now);
    if (tm) { put_u16(h + 90, (uint16_t)(tm->tm_yday + 1)); put_u16(h + 92, (uint16_t)(tm->tm_year + 1900)); }
    put_u16(h + 94, LAS_HEADER_SIZE);                         /* header size */
    put_u32(h + 96, LAS_HEADER_SIZE);                         /* offset to the first point record */
    put_u32(h + 100, 0);                                      /* number of variable-length records */
    h[104] = 0;                                               /* point data format 0 */
    put_u16(h + 105, LAS_RECORD_SIZE);
    put_u32(h + 107, (uint32_t)n);                            /* number of point records */
    put_u32(h + 111, (uint32_t)n);                            /* ...of which "return 1" */
    const double scale = 0.001;                               /* 1 mm per integer step */
    put_f64(h + 131, scale); put_f64(h + 139, scale); put_f64(h + 147, scale);
    put_f64(h + 155, mn.x);  put_f64(h + 163, mn.y);  put_f64(h + 171, mn.z);   /* offsets = the minimum */
    put_f64(h + 179, mx.x);  put_f64(h + 187, mn.x);
    put_f64(h + 195, mx.y);  put_f64(h + 203, mn.y);
    put_f64(h + 211, mx.z);  put_f64(h + 219, mn.z);
    fwrite(h, 1, sizeof h, f);

    /* Each point is stored as three 32-bit integers: stored = (metres - offset) / scale. */
    uint8_t rec[LAS_RECORD_SIZE];
    for (size_t i = 0; i < n; i++) {
        memset(rec, 0, sizeof rec);
        put_u32(rec + 0, (uint32_t)(int32_t)llround((pts[i].x - mn.x) / scale));
        put_u32(rec + 4, (uint32_t)(int32_t)llround((pts[i].y - mn.y) / scale));
        put_u32(rec + 8, (uint32_t)(int32_t)llround((pts[i].z - mn.z) / scale));
        rec[14] = 0x09;                                       /* return number 1 of 1 */
        fwrite(rec, 1, sizeof rec, f);
    }
    return fclose(f) == 0 ? 0 : -1;
}

/* ---- PLY ------------------------------------------------------------------------------- */
int save_ply(const Vec3 *pts, size_t n, const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    fprintf(f, "ply\nformat binary_little_endian 1.0\nelement vertex %zu\n"
               "property float x\nproperty float y\nproperty float z\nend_header\n", n);
    for (size_t i = 0; i < n; i++) {
        uint8_t rec[12];
        put_f32(rec, (float)pts[i].x);
        put_f32(rec + 4, (float)pts[i].y);
        put_f32(rec + 8, (float)pts[i].z);
        fwrite(rec, 1, sizeof rec, f);
    }
    return fclose(f) == 0 ? 0 : -1;
}

/* ---- TUM trajectory -------------------------------------------------------------------- */
int save_trajectory_tum(const TrajEntry *traj, size_t n, const char *path) {
    FILE *f = fopen(path, "w");
    if (!f) return -1;
    for (size_t i = 0; i < n; i++) {
        Quat q = quat_from_mat3(traj[i].T.R);
        fprintf(f, "%.6f %.5f %.5f %.5f %.6f %.6f %.6f %.6f\n", traj[i].t, traj[i].T.t.x, traj[i].T.t.y,
                traj[i].T.t.z, q.x, q.y, q.z, q.w);
    }
    return fclose(f) == 0 ? 0 : -1;
}

/* ---- everything ------------------------------------------------------------------------ */
void save_all(const Pipeline *p, const char *out_dir, LogFn log) {
    char path[1024], msg[1200];
    plat_mkdir(out_dir);

    PointCloud pc;
    pc_init(&pc);
    mapper_map_points(&p->mapper, &pc);
    if (pc.n == 0) {
        if (log) log("nothing mapped yet; no files written");
        pc_free(&pc);
        return;
    }
    int bad = 0;
    snprintf(path, sizeof path, "%s/map.las", out_dir);
    bad |= save_las(pc.p, pc.n, path);
    snprintf(path, sizeof path, "%s/map.laz", out_dir);
    bad |= save_laz(pc.p, pc.n, path);
    snprintf(path, sizeof path, "%s/map.ply", out_dir);
    bad |= save_ply(pc.p, pc.n, path);
    snprintf(path, sizeof path, "%s/trajectory.tum", out_dir);
    bad |= save_trajectory_tum(p->mapper.traj, p->mapper.traj_n, path);

    if (log) {
        if (bad) snprintf(msg, sizeof msg, "ERROR: could not write some files in %s", out_dir);
        else snprintf(msg, sizeof msg, "saved %zu map points + %zu poses to %s", pc.n, p->mapper.traj_n, out_dir);
        log(msg);
    }
    pc_free(&pc);
}
