/* ex10_pointers.c */
#include <stdio.h>

int main(void)
{
    int x = 42;
    int *p = &x;              /* p holds the address of x */

    printf("x = %d, *p = %d\n", x, *p);
    *p = 99;                  /* write THROUGH the pointer: changes x */
    printf("after *p = 99, x = %d\n", x);
    printf("p points at x? %s\n", p == &x ? "yes" : "no");
    return 0;
}
