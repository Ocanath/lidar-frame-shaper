/* ex02_types.c */
#include <stdio.h>
#include <stdint.h>

int main(void)
{
    int count = 7;              /* a whole number                   */
    double distance = 2.5;      /* a floating-point number          */
    char letter = 'A';          /* one character (really a small integer) */
    uint8_t byte = 255;         /* exactly 8 bits, 0..255           */
    int32_t signed32 = -40000;  /* exactly 32 bits, signed          */

    printf("count=%d distance=%f letter=%c byte=%u signed32=%d\n",
           count, distance, letter, (unsigned)byte, (int)signed32);
    printf("letter as a number: %d\n", letter);
    printf("sizeof(int)=%zu sizeof(double)=%zu sizeof(uint8_t)=%zu\n",
           sizeof(int), sizeof(double), sizeof(uint8_t));
    return 0;
}
