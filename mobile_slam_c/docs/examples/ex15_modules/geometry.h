/* ex15_modules/geometry.h */
#ifndef GEOMETRY_H
#define GEOMETRY_H

typedef struct { double x, y; } Point;

double point_distance(Point a, Point b);   /* declaration: what the module offers */
int point_count(void);                     /* how many distances were computed   */

#endif
