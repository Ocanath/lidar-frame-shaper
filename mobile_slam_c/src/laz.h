/*
 * laz.h - write LAZ files (LAS 1.2, point format 0, LASzip-compressed) with no external library.
 *
 * LAZ is a LAS file whose point records are compressed with the LASzip scheme: an adaptive
 * arithmetic coder predicts each point from the previous ones and stores only the surprise.
 * Typical result: a file 4-8x smaller than the same points in .las. YellowScan CloudStation,
 * CloudCompare, QGIS, PDAL, LAStools etc. read it.
 *
 * This writes exactly the layout the LASzip library calls "pointwise chunked" (compressor 2),
 * item POINT10 version 2, chunk size 50000, which every LAZ reader understands. Only x, y, z are
 * stored; intensity/classification/etc. are constant zero (a plain return 1 of 1), so the
 * encoder does not need the code paths for them.
 *
 * Streaming: points can be added one at a time, in any quantity, with constant memory (one
 * chunk of 50000 points is held at a time). Nothing is readable until laz_close() writes the
 * chunk table, so write to a temporary name and rename (save_laz does this for you).
 */
#ifndef LAZ_H
#define LAZ_H

#include <stddef.h>
#include <stdint.h>

#include "slam_math.h"

typedef struct LazWriter LazWriter;

/* `scale` is the coordinate resolution in metres (0.001 = 1 mm). Returns NULL if the file
 * cannot be created. The coordinate offset is 0, so |coordinate| must stay below
 * 2147483 m at 1 mm (checked: laz_add fails instead of wrapping). */
LazWriter *laz_open(const char *path, double scale);
/* Returns 0 on success, -1 on error (I/O failure, out of memory, coordinate out of range). */
int laz_add(LazWriter *w, double x, double y, double z);
/* Flushes the last chunk, writes the chunk table, fixes up the header, closes the file.
 * Returns 0 only if everything (including every earlier laz_add) succeeded. */
int laz_close(LazWriter *w);

/* Convenience: write n points to `path` safely - to "path.tmp" first, then rename over `path`,
 * so a power cut mid-write never destroys the previous good file. 0 on success. */
int save_laz(const Vec3 *pts, size_t n, const char *path);

#endif
