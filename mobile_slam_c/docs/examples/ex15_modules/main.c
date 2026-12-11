/* ex15_modules/main.c */
#include <stdio.h>
#include "geometry.h"

int main(void)
{
    Point a = {0, 0}, b = {3, 4};
    printf("distance = %g\n", point_distance(a, b));
    printf("distance = %g\n", point_distance(b, a));
    printf("calls so far: %d\n", point_count());
    return 0;
}
