/* ex07_arrays.c */
#include <stdio.h>

int main(void)
{
    double vert_deg[4] = {-15, 1, -13, 3};   /* 4 elements, initialised */
    int zeros[6] = {0};                       /* {0} sets every element to 0 */

    for (int i = 0; i < 4; i++) {
        printf("vert_deg[%d] = %g\n", i, vert_deg[i]);
    }

    /* A 3x3 matrix stored as one flat array of 9, row-major. */
    double m[9] = {1, 2, 3,
                   4, 5, 6,
                   7, 8, 9};
    int r = 1, c = 2;
    printf("element (row %d, col %d) = %g\n", r, c, m[3 * r + c]);

    printf("array of 4 doubles is %zu bytes, %zu elements\n",
           sizeof vert_deg, sizeof vert_deg / sizeof vert_deg[0]);
    printf("zeros[5] = %d\n", zeros[5]);
    return 0;
}
