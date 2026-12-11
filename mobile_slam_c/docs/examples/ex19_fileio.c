/* ex19_fileio.c */
#include <stdio.h>
#include <stdint.h>

int main(void)
{
    const char *path = "ex19_demo.bin";

    FILE *f = fopen(path, "wb");                    /* "wb" = write, binary */
    if (!f) { perror("fopen"); return 1; }          /* NULL means it failed */
    for (int i = 0; i < 3; i++) {
        uint8_t rec[3] = {(uint8_t)i, (uint8_t)(i * 10), 0xFF};
        if (fwrite(rec, 1, sizeof rec, f) != sizeof rec) { fclose(f); return 1; }
    }
    fclose(f);                                      /* flushes data and releases the file */

    f = fopen(path, "rb");                          /* "rb" = read, binary */
    if (!f) { perror("fopen"); return 1; }
    uint8_t rec[3];
    int n = 0;
    while (fread(rec, 1, sizeof rec, f) == sizeof rec) {      /* returns how many items it read */
        printf("record %d: %u %u 0x%02X\n", n++, (unsigned)rec[0], (unsigned)rec[1], (unsigned)rec[2]);
    }
    fclose(f);
    remove(path);                                   /* delete the demo file */
    return 0;
}
