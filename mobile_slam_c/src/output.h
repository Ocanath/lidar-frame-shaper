/*
 * output.h - save the map (LAS + PLY) and the trajectory (TUM format).
 *
 * The Python version used the laspy and Open3D libraries to write the files; here we write the
 * file formats ourselves. Both are simple binary formats: a fixed header followed by an array
 * of fixed-size records.
 */
#ifndef OUTPUT_H
#define OUTPUT_H

#include "mapper.h"
#include "pipeline.h"

/* Each returns 0 on success, -1 if the file could not be written. */
int save_las(const Vec3 *pts, size_t n, const char *path);   /* LAS 1.2, point format 0, 1 mm resolution */
int save_ply(const Vec3 *pts, size_t n, const char *path);   /* binary little-endian PLY, float xyz */
int save_trajectory_tum(const TrajEntry *traj, size_t n, const char *path);  /* "t x y z qx qy qz qw" */

/* Write map.las, map.ply and trajectory.tum into out_dir (created if needed). */
void save_all(const Pipeline *p, const char *out_dir, LogFn log);

#endif
