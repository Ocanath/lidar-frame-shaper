/* ex03_overflow.c */
#include <stdio.h>
#include <stdint.h>

int main(void)
{
    uint8_t u = 250;
    u = (uint8_t)(u + 10);        /* wraps around */
    printf("250 + 10 in a uint8_t = %u\n", (unsigned)u);

    int8_t s = -1;
    printf("int8_t -1 viewed as unsigned = %u\n", (unsigned)(uint8_t)s);
    return 0;
}
