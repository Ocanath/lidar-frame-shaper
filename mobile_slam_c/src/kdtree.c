#include "kdtree.h"

#include <stdlib.h>

static inline double coord(Vec3 p, int axis) { return axis == 0 ? p.x : (axis == 1 ? p.y : p.z); }

/* Rearrange idx[lo..hi] (inclusive) so that position k holds the element that would be there
 * if the range were sorted by `axis`, everything before it is <=, everything after is >=.
 * This is "quickselect" (Wirth's version, which copes well with many equal coordinates -
 * common here, because walls are flat). Average cost O(n). */
static void select_kth(const Vec3 *pts, int *idx, int axis, int lo, int hi, int k) {
    while (lo < hi) {
        double pivot = coord(pts[idx[k]], axis);
        int i = lo, j = hi;
        do {
            while (coord(pts[idx[i]], axis) < pivot) i++;
            while (pivot < coord(pts[idx[j]], axis)) j--;
            if (i <= j) {
                int tmp = idx[i]; idx[i] = idx[j]; idx[j] = tmp;
                i++;
                j--;
            }
        } while (i <= j);
        if (j < k) lo = i;
        if (k < i) hi = j;
    }
}

/* Build the subtree for idx[lo..hi) : split on the widest axis at the median. */
static void build_range(KdTree *t, int lo, int hi) {
    if (hi - lo <= 0) return;
    if (hi - lo == 1) { t->axis[lo] = 0; return; }

    Vec3 mn = t->pts[t->idx[lo]], mx = mn;
    for (int i = lo + 1; i < hi; i++) {
        Vec3 p = t->pts[t->idx[i]];
        if (p.x < mn.x) mn.x = p.x;
        if (p.y < mn.y) mn.y = p.y;
        if (p.z < mn.z) mn.z = p.z;
        if (p.x > mx.x) mx.x = p.x;
        if (p.y > mx.y) mx.y = p.y;
        if (p.z > mx.z) mx.z = p.z;
    }
    double ex = mx.x - mn.x, ey = mx.y - mn.y, ez = mx.z - mn.z;
    int axis = (ex >= ey && ex >= ez) ? 0 : (ey >= ez ? 1 : 2);

    int mid = lo + (hi - lo) / 2;
    select_kth(t->pts, t->idx, axis, lo, hi - 1, mid);
    t->axis[mid] = (unsigned char)axis;
    build_range(t, lo, mid);
    build_range(t, mid + 1, hi);
}

void kd_build(KdTree *t, const Vec3 *pts, size_t n) {
    t->pts = pts;
    t->n = n;
    t->idx = (int *)xmalloc(n * sizeof(int));
    t->axis = (unsigned char *)xmalloc(n);
    for (size_t i = 0; i < n; i++) t->idx[i] = (int)i;
    build_range(t, 0, (int)n);
}

void kd_free(KdTree *t) {
    free(t->idx);
    free(t->axis);
    t->idx = NULL;
    t->axis = NULL;
    t->n = 0;
}

/* ---- nearest neighbour ----------------------------------------------------------------- */
typedef struct {
    Vec3 q;
    double best_d2;
    int best;
} NnState;

static void nn_search(const KdTree *t, int lo, int hi, NnState *s) {
    if (hi - lo <= 0) return;
    int mid = lo + (hi - lo) / 2;
    int pi = t->idx[mid];
    Vec3 p = t->pts[pi];
    Vec3 d = v3_sub(s->q, p);
    double d2 = v3_dot(d, d);
    if (d2 < s->best_d2) { s->best_d2 = d2; s->best = pi; }

    int axis = t->axis[mid];
    double diff = coord(s->q, axis) - coord(p, axis);
    /* search the side the query is on first; only cross the splitting plane if a closer
     * point could possibly be on the other side */
    if (diff < 0) {
        nn_search(t, lo, mid, s);
        if (diff * diff < s->best_d2) nn_search(t, mid + 1, hi, s);
    } else {
        nn_search(t, mid + 1, hi, s);
        if (diff * diff < s->best_d2) nn_search(t, lo, mid, s);
    }
}

int kd_nearest(const KdTree *t, Vec3 q, double max_dist, double *out_d2) {
    NnState s = {q, max_dist * max_dist, -1};
    nn_search(t, 0, (int)t->n, &s);
    if (s.best >= 0 && out_d2) *out_d2 = s.best_d2;
    return s.best;
}

/* ---- k nearest within a radius --------------------------------------------------------- */
typedef struct {
    Vec3 q;
    double bound2;       /* current search radius^2: shrinks to the k-th best once we have k */
    int k, count;
    int *idx;
    double *d2;
} KnnState;

static void knn_insert(KnnState *s, int index, double d2) {
    int pos = s->count < s->k ? s->count : s->k - 1;     /* slot to (over)write */
    while (pos > 0 && s->d2[pos - 1] > d2) {             /* insertion sort: shift worse ones down */
        s->d2[pos] = s->d2[pos - 1];
        s->idx[pos] = s->idx[pos - 1];
        pos--;
    }
    s->d2[pos] = d2;
    s->idx[pos] = index;
    if (s->count < s->k) s->count++;
    if (s->count == s->k) s->bound2 = s->d2[s->k - 1];
}

static void knn_search(const KdTree *t, int lo, int hi, KnnState *s) {
    if (hi - lo <= 0) return;
    int mid = lo + (hi - lo) / 2;
    int pi = t->idx[mid];
    Vec3 p = t->pts[pi];
    Vec3 d = v3_sub(s->q, p);
    double d2 = v3_dot(d, d);
    if (d2 < s->bound2 || (d2 == s->bound2 && s->count < s->k)) knn_insert(s, pi, d2);

    int axis = t->axis[mid];
    double diff = coord(s->q, axis) - coord(p, axis);
    if (diff < 0) {
        knn_search(t, lo, mid, s);
        if (diff * diff <= s->bound2) knn_search(t, mid + 1, hi, s);
    } else {
        knn_search(t, mid + 1, hi, s);
        if (diff * diff <= s->bound2) knn_search(t, lo, mid, s);
    }
}

int kd_knn_radius(const KdTree *t, Vec3 q, double radius, int k, int *out_idx, double *out_d2) {
    KnnState s = {q, radius * radius, k, 0, out_idx, out_d2};
    knn_search(t, 0, (int)t->n, &s);
    return s.count;
}
