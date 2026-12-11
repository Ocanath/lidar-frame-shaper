/*
 * pointcloud.h - a growable array of 3-D points, and a voxel grid that averages points.
 *
 * PointCloud  : the C replacement for a numpy (N,3) array that you can append to.
 * VoxelGrid   : divides space into cubes ("voxels") of a fixed size and keeps, for each
 *               occupied cube, the running SUM and COUNT of the points that fell in it.
 *               The centroid (sum / count) of each cube is the downsampled point.
 *               It is a hash table: a point's cube coordinates are packed into one 64-bit
 *               key, and the key picks a slot, so adding a point is O(1) on average.
 *
 * The scanner's map is itself a VoxelGrid (cell size = --map-voxel), so adding a scan costs
 * time proportional to the NEW points, not to the whole map.
 */
#ifndef POINTCLOUD_H
#define POINTCLOUD_H

#include <stdint.h>

#include "slam_math.h"

typedef struct {
    Vec3 *p;
    size_t n, cap;
} PointCloud;

void pc_init(PointCloud *pc);
void pc_free(PointCloud *pc);            /* releases the memory; the struct can be reused */
void pc_clear(PointCloud *pc);           /* n = 0, keeps the memory */
void pc_push(PointCloud *pc, Vec3 p);

typedef struct {
    int64_t key;                         /* packed cube coordinates, or -1 if the slot is empty */
    double sx, sy, sz;                   /* sum of the points in this cube */
    uint32_t count;
} VoxelCell;

typedef struct {
    double size;                         /* cube edge length (m) */
    VoxelCell *cells;
    size_t cap;                          /* number of slots (always a power of two) */
    size_t used;                         /* occupied slots */
} VoxelGrid;

void voxelgrid_init(VoxelGrid *g, double voxel_size);
void voxelgrid_free(VoxelGrid *g);
void voxelgrid_add(VoxelGrid *g, Vec3 p);
void voxelgrid_to_cloud(const VoxelGrid *g, PointCloud *out);   /* appends one centroid per cube */

#endif
