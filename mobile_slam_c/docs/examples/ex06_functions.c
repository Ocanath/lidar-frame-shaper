/* ex06_functions.c */
#include <stdio.h>

static double square(double x);          /* prototype: promises the function exists */

static int clamp_int(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void report(const char *label, double value)
{
    printf("%s = %.2f\n", label, value);   /* void: returns nothing */
}

int main(void)
{
    report("square(3)", square(3.0));
    printf("clamp_int(15, 0, 10) = %d\n", clamp_int(15, 0, 10));
    return 0;
}

static double square(double x)           /* the definition, after its first use */
{
    return x * x;
}
