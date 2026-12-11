#include "recording.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "platform.h"

static const char MAGIC[10] = {'L', 'S', 'L', 'A', 'M', 'R', 'E', 'C', '1', '\n'};

struct Recorder { FILE *f; };
struct RecReader { FILE *f; };

/* Write/read a double as 8 little-endian bytes, independent of the CPU's own byte order. */
static void put_f64(uint8_t *out, double v) {
    uint64_t bits;
    memcpy(&bits, &v, 8);
    for (int i = 0; i < 8; i++) out[i] = (uint8_t)(bits >> (8 * i));
}
static double get_f64(const uint8_t *in) {
    uint64_t bits = 0;
    for (int i = 0; i < 8; i++) bits |= (uint64_t)in[i] << (8 * i);
    double v;
    memcpy(&v, &bits, 8);
    return v;
}

Recorder *recorder_open(const char *path) {
    FILE *f = fopen(path, "wb"); /* "b" = binary: no newline translation on Windows */
    if (!f) return NULL;
    fwrite(MAGIC, 1, sizeof MAGIC, f);
    Recorder *r = (Recorder *)malloc(sizeof *r);
    if (!r) { fclose(f); return NULL; }
    r->f = f;
    return r;
}

void recorder_write(Recorder *r, int stream, double rx_s, const uint8_t *payload, size_t len) {
    uint8_t head[11];
    head[0] = (uint8_t)stream;
    put_f64(head + 1, rx_s);
    head[9] = (uint8_t)(len & 0xFF);
    head[10] = (uint8_t)((len >> 8) & 0xFF);
    fwrite(head, 1, sizeof head, r->f);
    fwrite(payload, 1, len, r->f);
}

void recorder_sync(Recorder *r) {
    if (r) plat_fsync(r->f);
}

void recorder_close(Recorder *r) {
    if (!r) return;
    fclose(r->f);
    free(r);
}

RecReader *recreader_open(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    char magic[sizeof MAGIC];
    if (fread(magic, 1, sizeof magic, f) != sizeof magic || memcmp(magic, MAGIC, sizeof MAGIC) != 0) {
        fclose(f);
        return NULL;
    }
    RecReader *r = (RecReader *)malloc(sizeof *r);
    if (!r) { fclose(f); return NULL; }
    r->f = f;
    return r;
}

int recreader_next(RecReader *r, int *stream, double *rx_s, uint8_t *payload, size_t *len) {
    uint8_t head[11];
    if (fread(head, 1, sizeof head, r->f) != sizeof head) return 0;
    size_t n = (size_t)head[9] | ((size_t)head[10] << 8);
    if (n > REC_MAX_PAYLOAD) return 0;                 /* corrupt record */
    if (fread(payload, 1, n, r->f) != n) return 0;     /* truncated file */
    *stream = head[0];
    *rx_s = get_f64(head + 1);
    *len = n;
    return 1;
}

void recreader_close(RecReader *r) {
    if (!r) return;
    fclose(r->f);
    free(r);
}
