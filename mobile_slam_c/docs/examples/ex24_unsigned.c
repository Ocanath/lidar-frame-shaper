/* ex24_unsigned.c */
#include <stdio.h>
#include <stddef.h>

int main(void)
{
    size_t a = 3, b = 5;
    printf("3 - 5 as size_t is %s\n", (a - b) > 1000000 ? "a huge number" : "-2");

    /* "for (size_t i = n - 1; i >= 0; i--)" NEVER ends: an unsigned i is always >= 0.
       To count down safely, test before decrementing: */
    int data[3] = {10, 20, 30};
    for (size_t i = 3; i-- > 0; ) printf("%d%c", data[i], i ? ' ' : '\n');
    return 0;
}
