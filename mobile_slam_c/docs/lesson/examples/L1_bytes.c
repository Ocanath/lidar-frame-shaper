/* L1_bytes.c - turn raw bytes from the wire into numbers (the job of packets.c) */
#include <stdint.h>
#include <stdio.h>

/* Little-endian: the LOWEST byte comes first. Same function as packets.c uses. */
static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

int main(void)
{
    /* The first 7 bytes of one 103-byte LiDAR block, exactly as they arrive. */
    const uint8_t blk[7] = {0xFF, 0xEE, 0x34, 0x12, 0x00, 0xC0, 0xFF};

    printf("flag bytes:      %02X %02X   (a valid block starts FF EE)\n", blk[0], blk[1]);

    uint16_t az_raw = rd_u16(blk + 2);
    printf("azimuth:         0x%04X = %u   -> %.2f degrees\n", az_raw, az_raw, az_raw * 0.01);
    printf("  (read big-endian by mistake: 0x%02X%02X = %u -> %.2f degrees)\n",
           blk[2], blk[3], (unsigned)(blk[2] << 8 | blk[3]), (blk[2] << 8 | blk[3]) * 0.01);

    /* The motor angle is a 24-bit signed number. C has no 24-bit type, so we build it in 32 bits. */
    int32_t raw = (int32_t)(blk[4] | (blk[5] << 8) | (blk[6] << 16));
    printf("motor, as built: 0x%06X = %d   -> %.1f rad   (WRONG: the sign was lost)\n",
           (unsigned)raw, (int)raw, raw / 16384.0);

    if (raw & 0x800000) raw -= 0x1000000;   /* sign-extend: bit 23 set means negative */
    printf("motor, fixed:    %d   -> %.4f rad   (Q14: divide by 2^14 = 16384)\n", (int)raw, raw / 16384.0);
    return 0;
}
