/* ex18_bytes.c */
#include <stdio.h>
#include <stdint.h>

static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int main(void)
{
    uint8_t packet[] = {0x28, 0x23,                 /* a 16-bit value: 0x2328 = 9000 */
                        0x40, 0x42, 0x0F, 0x00,     /* a 32-bit value: 0x000F4240 = 1,000,000 */
                        0x00, 0xE0, 0xFF};          /* a 24-bit signed value */

    printf("u16 = %u\n", (unsigned)rd_u16(packet));
    printf("u32 = %lu\n", (unsigned long)rd_u32(packet + 2));

    int32_t raw = (int32_t)(packet[6] | (packet[7] << 8) | (packet[8] << 16));
    printf("24-bit raw as unsigned = 0x%06X = %d\n", (unsigned)raw, (int)raw);
    if (raw & 0x800000) raw -= 0x1000000;            /* sign-extend from 24 bits */
    printf("sign-extended = %d  ->  %.4f rad in Q14\n", (int)raw, raw / 16384.0);
    return 0;
}
