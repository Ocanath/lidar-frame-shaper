/* ex20_return_array.c */
#include <stdio.h>

typedef struct { double m[4]; } Mat2;      /* 2x2, row-major */

static Mat2 mat2_mul(Mat2 a, Mat2 b)
{
    Mat2 r;
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++)
            r.m[2 * i + j] = a.m[2 * i] * b.m[j] + a.m[2 * i + 1] * b.m[2 + j];
    return r;
}

int main(void)
{
    Mat2 a = {{1, 2, 3, 4}};               /* outer braces: the struct; inner braces: its array */
    Mat2 id = {{1, 0, 0, 1}};
    Mat2 p = mat2_mul(a, id);
    printf("%g %g\n%g %g\n", p.m[0], p.m[1], p.m[2], p.m[3]);

    Mat2 c = a;                            /* the array inside is copied too */
    c.m[0] = 99;
    printf("a.m[0]=%g c.m[0]=%g\n", a.m[0], c.m[0]);
    return 0;
}
