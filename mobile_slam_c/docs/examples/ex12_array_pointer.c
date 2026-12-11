/* ex12_array_pointer.c */
#include <stdio.h>
#include <stdint.h>

int main(void)
{
    uint8_t data[6] = {0x28, 0x23, 0xFF, 0xEE, 0x10, 0x00};

    const uint8_t *p = data;       /* an array name becomes a pointer to its first element */
    printf("p[0]=0x%02X  p[1]=0x%02X\n", p[0], p[1]);
    printf("*(p+2)=0x%02X  (the same as p[2])\n", *(p + 2));

    const uint8_t *block = data + 2;     /* pointer arithmetic: 2 elements further on */
    printf("block[0]=0x%02X block[1]=0x%02X\n", block[0], block[1]);

    int dist = (int)(block - data);      /* subtracting pointers counts elements */
    printf("block is %d elements after data\n", dist);
    return 0;
}
