/* ex15_modules/geometry.c */
#include "geometry.h"
#include <math.h>

static int g_calls = 0;                    /* private to this file */

double point_distance(Point a, Point b)
{
    g_calls++;
    return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
}

int point_count(void) { return g_calls; }
