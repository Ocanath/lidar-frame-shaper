/* ex13_struct.c */
#include <stdio.h>
#include <math.h>

typedef struct { double x, y, z; } Vec3;

static Vec3 v3_add(Vec3 a, Vec3 b)            /* structs can be passed and returned by value */
{
    Vec3 r = {a.x + b.x, a.y + b.y, a.z + b.z};
    return r;
}

static double v3_norm(const Vec3 *v)          /* or passed by pointer: no copy */
{
    return sqrt(v->x * v->x + v->y * v->y + v->z * v->z);
}

static void v3_scale_in_place(Vec3 *v, double k)
{
    v->x *= k;  v->y *= k;  v->z *= k;        /* modifies the caller's struct */
}

int main(void)
{
    Vec3 a = {1.0, 2.0, 2.0};                 /* initialise by position */
    Vec3 b = {.z = 4.0};                      /* initialise by name; the rest become 0 */
    Vec3 c = v3_add(a, b);

    printf("c = (%g, %g, %g)\n", c.x, c.y, c.z);
    printf("|a| = %g\n", v3_norm(&a));
    v3_scale_in_place(&a, 2.0);
    printf("a after scaling = (%g, %g, %g)\n", a.x, a.y, a.z);
    return 0;
}
