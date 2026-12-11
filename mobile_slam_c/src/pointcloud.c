#include "pointcloud.h"

#include <string.h>

/* ---- PointCloud ------------------------------------------------------------------------ */
void pc_init(PointCloud *pc) { pc->p = NULL; pc->n = pc->cap = 0; }

void pc_free(PointCloud *pc) {
    free(pc->p);
    pc_init(pc);
}

void pc_clear(PointCloud *pc) { pc->n = 0; }

void pc_push(PointCloud *pc, Vec3 p) {
    if (pc->n == pc->cap) { /* full: double the capacity (amortised O(1) per push) */
        pc->cap = pc->cap ? pc->cap * 2 : 1024;
        pc->p = (Vec3 *)xrealloc(pc->p, pc->cap * sizeof(Vec3));
    }
    pc->p[pc->n++] = p;
}

/* ---- VoxelGrid ------------------------------------------------------------------------- */
#define CELL_BITS 21
#define CELL_MASK ((1LL << CELL_BITS) - 1)
#define CELL_OFFSET (1LL << (CELL_BITS - 1))   /* shifts negative cube indices to positive */
#define EMPTY_KEY (-1LL)

static void table_alloc(VoxelGrid *g, size_t cap) {
    g->cap = cap;
    g->cells = (VoxelCell *)xmalloc(cap * sizeof(VoxelCell));
    for (size_t i = 0; i < cap; i++) {
        g->cells[i].key = EMPTY_KEY;
        g->cells[i].sx = g->cells[i].sy = g->cells[i].sz = 0.0;
        g->cells[i].count = 0;
    }
}

void voxelgrid_init(VoxelGrid *g, double voxel_size) {
    g->size = voxel_size;
    g->used = 0;
    table_alloc(g, 1024);
}

void voxelgrid_free(VoxelGrid *g) {
    free(g->cells);
    g->cells = NULL;
    g->cap = g->used = 0;
}

/* Pack the three integer cube coordinates into one 63-bit key (21 bits each). */
static int64_t cube_key(double size, Vec3 p) {
    int64_t ix = (int64_t)floor(p.x / size) + CELL_OFFSET;
    int64_t iy = (int64_t)floor(p.y / size) + CELL_OFFSET;
    int64_t iz = (int64_t)floor(p.z / size) + CELL_OFFSET;
    return (ix & CELL_MASK) | ((iy & CELL_MASK) << CELL_BITS) | ((iz & CELL_MASK) << (2 * CELL_BITS));
}

/* Find the slot for `key`: start at its hash position and walk forward until we hit either
 * the key (found) or an empty slot (not present). This is "open addressing, linear probing". */
static size_t find_slot(const VoxelCell *cells, size_t cap, int64_t key) {
    uint64_t h = (uint64_t)key * 0x9E3779B97F4A7C15ULL; /* multiply by a big odd constant to scramble the bits... */
    h ^= h >> 32;                                       /* ...then fold the top half down so every bit of the key matters */
    size_t i = (size_t)h & (cap - 1);
    while (cells[i].key != EMPTY_KEY && cells[i].key != key) i = (i + 1) & (cap - 1);
    return i;
}

static void table_grow(VoxelGrid *g) {
    VoxelCell *old = g->cells;
    size_t old_cap = g->cap;
    table_alloc(g, old_cap * 2);
    for (size_t i = 0; i < old_cap; i++)
        if (old[i].key != EMPTY_KEY) g->cells[find_slot(g->cells, g->cap, old[i].key)] = old[i];
    free(old);
}

void voxelgrid_add(VoxelGrid *g, Vec3 p) {
    if ((g->used + 1) * 2 > g->cap) table_grow(g); /* keep the table at most half full */
    int64_t key = cube_key(g->size, p);
    VoxelCell *c = &g->cells[find_slot(g->cells, g->cap, key)];
    if (c->key == EMPTY_KEY) { c->key = key; g->used++; }
    c->sx += p.x;
    c->sy += p.y;
    c->sz += p.z;
    c->count++;
}

void voxelgrid_to_cloud(const VoxelGrid *g, PointCloud *out) {
    for (size_t i = 0; i < g->cap; i++) {
        const VoxelCell *c = &g->cells[i];
        if (c->key != EMPTY_KEY) pc_push(out, v3(c->sx / c->count, c->sy / c->count, c->sz / c->count));
    }
}
