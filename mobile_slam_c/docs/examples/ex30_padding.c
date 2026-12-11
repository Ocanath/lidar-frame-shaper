/* ex30_padding.c */
#include <stdio.h>
#include <stdint.h>

struct Padded { uint32_t seq; uint64_t t_us; };      /* 4 + 8, but 8-aligned */

#pragma pack(push, 1)
struct Packed { uint32_t seq; uint64_t t_us; };      /* exactly 4 + 8 */
#pragma pack(pop)

int main(void)
{
    printf("padded: %zu bytes, packed: %zu bytes\n", sizeof(struct Padded), sizeof(struct Packed));
    return 0;
}
