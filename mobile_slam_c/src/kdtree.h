/*
 * kdtree.h - a static k-d tree for nearest-neighbour search in 3-D.
 *
 * The C replacement for scipy.spatial.cKDTree. "Static" means you build it once from a
 * fixed set of points and then only query it - exactly how ICP uses the map.
 *
 * The tree does not copy the points: `pts` must stay alive and unchanged while the tree is
 * in use. Internally it only stores a permutation of point indices, ordered so that the
 * median of every range is that range's tree node (an implicit balanced binary tree).
 */
#ifndef KDTREE_H
#define KDTREE_H

#include "slam_math.h"

typedef struct {
    const Vec3 *pts;
    int *idx;                 /* permutation of 0..n-1: the tree, stored implicitly */
    unsigned char *axis;      /* split axis (0,1,2) of the node stored at each position */
    size_t n;
} KdTree;

void kd_build(KdTree *t, const Vec3 *pts, size_t n);
void kd_free(KdTree *t);

/* Nearest point to q closer than max_dist. Returns its index, or -1 if there is none.
 * *out_d2 receives the squared distance. */
int kd_nearest(const KdTree *t, Vec3 q, double max_dist, double *out_d2);

/* Up to k nearest points within `radius` of q, nearest first. Returns how many were found;
 * out_idx[] and out_d2[] must have room for k entries. */
int kd_knn_radius(const KdTree *t, Vec3 q, double radius, int k, int *out_idx, double *out_d2);

#endif
