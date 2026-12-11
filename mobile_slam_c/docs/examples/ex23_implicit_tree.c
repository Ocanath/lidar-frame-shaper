/* ex23_implicit_tree.c */
#include <stdio.h>

static int find(const int *a, int lo, int hi, int target, int *steps)
{
    if (lo >= hi) return -1;                 /* base case: empty range */
    (*steps)++;
    int mid = lo + (hi - lo) / 2;
    if (a[mid] == target) return mid;
    if (target < a[mid]) return find(a, lo, mid, target, steps);   /* left:  [lo, mid)    */
    return find(a, mid + 1, hi, target, steps);                    /* right: [mid+1, hi)  */
}

int main(void)
{
    int a[15] = {2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47};

    int steps = 0;
    int where = find(a, 0, 15, 37, &steps);
    printf("37 is at index %d, found in %d steps (a plain scan needs 12)\n", where, steps);

    steps = 0;
    where = find(a, 0, 15, 40, &steps);
    printf("40 gives %d after %d steps\n", where, steps);
    return 0;
}
