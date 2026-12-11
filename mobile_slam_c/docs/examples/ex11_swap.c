/* ex11_swap.c */
#include <stdio.h>

static void swap_copy(int a, int b) { int t = a; a = b; b = t; }      /* swaps copies only */
static void swap_ptr(int *a, int *b) { int t = *a; *a = *b; *b = t; } /* swaps the originals */

int main(void)
{
    int x = 1, y = 2;
    swap_copy(x, y);
    printf("after swap_copy: x=%d y=%d\n", x, y);
    swap_ptr(&x, &y);
    printf("after swap_ptr:  x=%d y=%d\n", x, y);
    return 0;
}
