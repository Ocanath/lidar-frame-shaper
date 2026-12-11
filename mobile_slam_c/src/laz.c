/*
 * laz.c - LASzip-compatible LAZ writer (LAS 1.2, point format 0). See laz.h.
 *
 * Layout of the file:
 *
 *   227 bytes   LAS 1.2 public header (point format byte has bit 7 set = "compressed")
 *    54 bytes   VLR header   user "laszip encoded", record id 22204
 *    40 bytes   VLR payload  tells the reader which compressor/version/chunk size was used
 *     8 bytes   offset of the chunk table (patched at the end)
 *     ...       chunks: each = first point stored raw (20 bytes) + arithmetic-coded rest
 *     ...       chunk table: version, count, then each chunk's byte size, itself compressed
 *
 * Compression = prediction + arithmetic coding:
 *   - x and y are predicted by the median of the last 5 steps; z by the previous z. Only the
 *     prediction error ("corrector") is coded.
 *   - The corrector is coded as (k, low bits): k says how many bits the number needs (coded with
 *     an adaptive model, so common sizes cost fractions of a bit), the bits below the top few
 *     are sent raw.
 *   - The arithmetic coder turns those probabilities into bytes.
 * The decoder runs the identical models and predictions, so it recovers every integer exactly.
 * All models restart at each chunk, so chunks can be decoded independently.
 */
#include "laz.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "platform.h"

#define LAZ_CHUNK_SIZE 50000u

/* ---- arithmetic coder (constants fixed by the LASzip format) -------------------------------- */
#define AC_MIN_LENGTH 0x01000000u
#define AC_MAX_LENGTH 0xFFFFFFFFu
#define BM_LENGTH_SHIFT 13
#define BM_MAX_COUNT (1u << BM_LENGTH_SHIFT)
#define DM_LENGTH_SHIFT 15
#define DM_MAX_COUNT (1u << DM_LENGTH_SHIFT)

typedef struct {
    uint8_t *buf;
    size_t n, cap;
    uint32_t base, length;
    int failed;
} Enc;

static void enc_reset(Enc *e) {
    e->n = 0;
    e->base = 0;
    e->length = AC_MAX_LENGTH;
}

static void enc_byte(Enc *e, uint8_t b) {
    if (e->n == e->cap) {
        size_t cap = e->cap ? e->cap * 2 : 4096;
        uint8_t *nb = (uint8_t *)realloc(e->buf, cap);
        if (!nb) { e->failed = 1; return; }
        e->buf = nb;
        e->cap = cap;
    }
    e->buf[e->n++] = b;
}

/* base overflowed past 2^32: add one to the bytes already written (a carry ripples backwards). */
static void enc_carry(Enc *e) {
    size_t i = e->n;
    while (i > 0 && e->buf[i - 1] == 0xFF) { e->buf[i - 1] = 0; i--; }
    if (i > 0) e->buf[i - 1]++;
}

static void enc_renorm(Enc *e) {
    do {
        enc_byte(e, (uint8_t)(e->base >> 24));
        e->base <<= 8;
    } while ((e->length <<= 8) < AC_MIN_LENGTH);
}

static void enc_done(Enc *e) {
    uint32_t init_base = e->base;
    int another_byte = 1;
    if (e->length > 2 * AC_MIN_LENGTH) {
        e->base += AC_MIN_LENGTH;
        e->length = AC_MIN_LENGTH >> 1;
    } else {
        e->base += AC_MIN_LENGTH >> 1;
        e->length = AC_MIN_LENGTH >> 9;
        another_byte = 0;
    }
    if (init_base > e->base) enc_carry(e);
    enc_renorm(e);
    enc_byte(e, 0); /* padding so the decoder's 4-byte look-ahead never reads past the chunk */
    enc_byte(e, 0);
    if (another_byte) enc_byte(e, 0);
}

/* Adaptive model for a yes/no decision. */
typedef struct { uint32_t c0, count, p0, cycle, until; } BitModel;

static void bm_init(BitModel *m) {
    m->c0 = 1;
    m->count = 2;
    m->p0 = 1u << (BM_LENGTH_SHIFT - 1);
    m->cycle = m->until = 4;
}

static void bm_update(BitModel *m) {
    if ((m->count += m->cycle) > BM_MAX_COUNT) {
        m->count = (m->count + 1) >> 1;
        m->c0 = (m->c0 + 1) >> 1;
        if (m->c0 == m->count) ++m->count;
    }
    uint32_t scale = 0x80000000u / m->count;
    m->p0 = (m->c0 * scale) >> (31 - BM_LENGTH_SHIFT);
    m->cycle = (5 * m->cycle) >> 2;
    if (m->cycle > 64) m->cycle = 64;
    m->until = m->cycle;
}

static void enc_bit(Enc *e, BitModel *m, uint32_t sym) {
    uint32_t x = m->p0 * (e->length >> BM_LENGTH_SHIFT);
    if (sym == 0) {
        e->length = x;
        ++m->c0;
    } else {
        uint32_t init_base = e->base;
        e->base += x;
        e->length -= x;
        if (init_base > e->base) enc_carry(e);
    }
    if (e->length < AC_MIN_LENGTH) enc_renorm(e);
    if (--m->until == 0) bm_update(m);
}

/* Adaptive model for a symbol out of `n` possibilities. */
typedef struct {
    uint32_t n, last, total, cycle, until;
    uint32_t *dist; /* cumulative probability (scaled to 2^15) of symbols below k */
    uint32_t *cnt;  /* how often each symbol has been seen */
} SymModel;

static int sm_alloc(SymModel *m, uint32_t n) {
    m->n = n;
    m->last = n - 1;
    m->dist = (uint32_t *)malloc(n * sizeof(uint32_t));
    m->cnt = (uint32_t *)malloc(n * sizeof(uint32_t));
    return (m->dist && m->cnt) ? 0 : -1;
}

static void sm_free(SymModel *m) {
    free(m->dist);
    free(m->cnt);
    m->dist = m->cnt = NULL;
}

static void sm_update(SymModel *m) {
    if ((m->total += m->cycle) > DM_MAX_COUNT) {
        m->total = 0;
        for (uint32_t k = 0; k < m->n; k++) m->total += (m->cnt[k] = (m->cnt[k] + 1) >> 1);
    }
    uint32_t sum = 0, scale = 0x80000000u / m->total;
    for (uint32_t k = 0; k < m->n; k++) {
        m->dist[k] = (scale * sum) >> (31 - DM_LENGTH_SHIFT);
        sum += m->cnt[k];
    }
    m->cycle = (5 * m->cycle) >> 2;
    uint32_t max_cycle = (m->n + 6) << 3;
    if (m->cycle > max_cycle) m->cycle = max_cycle;
    m->until = m->cycle;
}

static void sm_init(SymModel *m) {
    m->total = 0;
    m->cycle = m->n;
    for (uint32_t k = 0; k < m->n; k++) m->cnt[k] = 1;
    sm_update(m);
    m->until = m->cycle = (m->n + 6) >> 1;
}

static void enc_symbol(Enc *e, SymModel *m, uint32_t sym) {
    uint32_t x, init_base = e->base;
    if (sym == m->last) {
        x = m->dist[sym] * (e->length >> DM_LENGTH_SHIFT);
        e->base += x;
        e->length -= x;
    } else {
        e->length >>= DM_LENGTH_SHIFT;
        x = m->dist[sym] * e->length;
        e->base += x;
        e->length = m->dist[sym + 1] * e->length - x;
    }
    if (init_base > e->base) enc_carry(e);
    if (e->length < AC_MIN_LENGTH) enc_renorm(e);
    ++m->cnt[sym];
    if (--m->until == 0) sm_update(m);
}

/* Equiprobable bits (no model). */
static void enc_bits(Enc *e, uint32_t bits, uint32_t sym) {
    if (bits > 19) {
        uint32_t tmp = sym & 0xFFFFu;
        sym >>= 16;
        bits -= 16;
        uint32_t init_base = e->base;
        e->base += tmp * (e->length >>= 16);
        if (init_base > e->base) enc_carry(e);
        if (e->length < AC_MIN_LENGTH) enc_renorm(e);
    }
    uint32_t init_base = e->base;
    e->base += sym * (e->length >>= bits);
    if (init_base > e->base) enc_carry(e);
    if (e->length < AC_MIN_LENGTH) enc_renorm(e);
}

/* ---- 32-bit integer compressor (LASzip "IntegerCompressor", bits = 32) ------------------------ */
#define IC_BITS_HIGH 8
#define IC_CORR_BITS 32

typedef struct {
    uint32_t contexts;
    uint32_t k;                          /* bit count of the last corrector: used as context for the next field */
    SymModel *mbits;                     /* [contexts]: models the bit count k */
    SymModel mcorr[IC_CORR_BITS + 1];    /* [1..32]: models the top bits of the corrector */
    BitModel mcorr0;                     /* corrector of 0 or 1 */
} IntComp;

static int ic_alloc(IntComp *ic, uint32_t contexts) {
    memset(ic, 0, sizeof *ic);
    ic->contexts = contexts;
    ic->mbits = (SymModel *)calloc(contexts, sizeof(SymModel));
    if (!ic->mbits) return -1;
    for (uint32_t c = 0; c < contexts; c++)
        if (sm_alloc(&ic->mbits[c], IC_CORR_BITS + 1) != 0) return -1;
    for (uint32_t i = 1; i <= IC_CORR_BITS; i++)
        if (sm_alloc(&ic->mcorr[i], 1u << (i <= IC_BITS_HIGH ? i : IC_BITS_HIGH)) != 0) return -1;
    return 0;
}

static void ic_free(IntComp *ic) {
    if (ic->mbits) for (uint32_t c = 0; c < ic->contexts; c++) sm_free(&ic->mbits[c]);
    free(ic->mbits);
    for (uint32_t i = 1; i <= IC_CORR_BITS; i++) sm_free(&ic->mcorr[i]);
    memset(ic, 0, sizeof *ic);
}

static void ic_init(IntComp *ic) {
    for (uint32_t c = 0; c < ic->contexts; c++) sm_init(&ic->mbits[c]);
    bm_init(&ic->mcorr0);
    for (uint32_t i = 1; i <= IC_CORR_BITS; i++) sm_init(&ic->mcorr[i]);
    ic->k = 0;
}

static void ic_compress(Enc *e, IntComp *ic, int32_t pred, int32_t real, uint32_t ctx) {
    int32_t c = (int32_t)((uint32_t)real - (uint32_t)pred); /* corrector; 32-bit wrap-around is intended */
    /* smallest k such that c lies in [-(2^k - 1), 2^k] */
    uint32_t c1 = (c <= 0) ? (uint32_t)(-(int64_t)c) : (uint32_t)(c - 1);
    uint32_t k = 0;
    while (c1) { c1 >>= 1; k++; }
    ic->k = k;
    enc_symbol(e, &ic->mbits[ctx], k);
    if (k == 0) {
        enc_bit(e, &ic->mcorr0, (uint32_t)c); /* c is 0 or 1 */
    } else if (k < 32) {
        int64_t v = c;
        if (v < 0) v += ((int64_t)1 << k) - 1; /* map to the k-bit interval [0, 2^k - 1] */
        else v -= 1;
        uint32_t u = (uint32_t)v;
        if (k <= IC_BITS_HIGH) {
            enc_symbol(e, &ic->mcorr[k], u);
        } else {
            uint32_t k1 = k - IC_BITS_HIGH;
            enc_symbol(e, &ic->mcorr[k], u >> k1);
            enc_bits(e, k1, u & ((1u << k1) - 1));
        }
    }
    /* k == 32 (the two extreme values) carries no further bits */
}

/* ---- streaming median of the last 5 values (LASzip's StreamingMedian5) -------------------------- */
typedef struct { int32_t v[5]; int high; } Med5;

static void med_init(Med5 *m) { memset(m->v, 0, sizeof m->v); m->high = 1; }
static int32_t med_get(const Med5 *m) { return m->v[2]; }
static void med_add(Med5 *m, int32_t x) {
    int32_t *v = m->v;
    if (m->high) {
        if (x < v[2]) {
            v[4] = v[3];
            v[3] = v[2];
            if (x < v[0]) { v[2] = v[1]; v[1] = v[0]; v[0] = x; }
            else if (x < v[1]) { v[2] = v[1]; v[1] = x; }
            else v[2] = x;
        } else {
            m->high = 0;
            if (x < v[3]) { v[4] = v[3]; v[3] = x; }
            else v[4] = x;
        }
    } else {
        if (v[2] < x) {
            v[0] = v[1];
            v[1] = v[2];
            if (v[4] < x) { v[2] = v[3]; v[3] = v[4]; v[4] = x; }
            else if (v[3] < x) { v[2] = v[3]; v[3] = x; }
            else v[2] = x;
        } else {
            m->high = 1;
            if (v[1] < x) { v[0] = v[1]; v[1] = x; }
            else v[0] = x;
        }
    }
}

/* ---- little-endian helpers -------------------------------------------------------------------- */
static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_u64(uint8_t *p, uint64_t v) { for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_f64(uint8_t *p, double d) { uint64_t b; memcpy(&b, &d, 8); put_u64(p, b); }

#define LAS_HEADER_SIZE 227
#define VLR_HEADER_SIZE 54
#define LAZ_VLR_PAYLOAD 40 /* 34 fixed bytes + one 6-byte item */
#define POINT_DATA_OFFSET (LAS_HEADER_SIZE + VLR_HEADER_SIZE + LAZ_VLR_PAYLOAD)
#define LAS_RECORD_SIZE 20

struct LazWriter {
    FILE *f;
    double scale;
    int failed;
    uint64_t count;
    int32_t mn[3], mx[3];
    /* chunk state */
    uint32_t in_chunk;
    uint8_t first_raw[LAS_RECORD_SIZE];
    int32_t last[3];
    int32_t last_height;
    Med5 mx5, my5;
    Enc enc;
    SymModel changed;       /* "which attributes changed" symbol: always 0 for us */
    IntComp dx, dy, dz;
    /* chunk table */
    uint32_t *chunk_bytes;
    size_t n_chunks, cap_chunks;
};

static void write_header(LazWriter *w) {
    uint8_t h[LAS_HEADER_SIZE];
    memset(h, 0, sizeof h);
    memcpy(h, "LASF", 4);
    h[24] = 1; h[25] = 2;                          /* LAS 1.2 */
    memcpy(h + 26, "mobile_slam_c", 13);           /* system identifier */
    memcpy(h + 58, "mobile_slam_c", 13);           /* generating software */
    time_t now = time(NULL);
    struct tm *tm = gmtime(&now);
    if (tm) { put_u16(h + 90, (uint16_t)(tm->tm_yday + 1)); put_u16(h + 92, (uint16_t)(tm->tm_year + 1900)); }
    put_u16(h + 94, LAS_HEADER_SIZE);
    put_u32(h + 96, POINT_DATA_OFFSET);
    put_u32(h + 100, 1);                           /* one VLR: the LASzip description */
    h[104] = 0x80 | 0;                             /* point format 0, compressed */
    put_u16(h + 105, LAS_RECORD_SIZE);
    uint32_t n32 = w->count > 0xFFFFFFFFu ? 0 : (uint32_t)w->count;
    put_u32(h + 107, n32);
    put_u32(h + 111, n32);                         /* "return 1" count */
    put_f64(h + 131, w->scale); put_f64(h + 139, w->scale); put_f64(h + 147, w->scale);
    /* offsets (155..178) stay 0 */
    double mn[3] = {0, 0, 0}, mx[3] = {0, 0, 0};
    if (w->count) for (int i = 0; i < 3; i++) { mn[i] = w->mn[i] * w->scale; mx[i] = w->mx[i] * w->scale; }
    put_f64(h + 179, mx[0]); put_f64(h + 187, mn[0]);
    put_f64(h + 195, mx[1]); put_f64(h + 203, mn[1]);
    put_f64(h + 211, mx[2]); put_f64(h + 219, mn[2]);

    uint8_t vlr[VLR_HEADER_SIZE + LAZ_VLR_PAYLOAD];
    memset(vlr, 0, sizeof vlr);
    memcpy(vlr + 2, "laszip encoded", 14);        /* user id (16 bytes, zero padded) */
    put_u16(vlr + 18, 22204);                      /* record id of the LASzip VLR */
    put_u16(vlr + 20, LAZ_VLR_PAYLOAD);
    memcpy(vlr + 22, "mobile_slam_c LAZ", 17);     /* description */
    uint8_t *p = vlr + VLR_HEADER_SIZE;
    put_u16(p + 0, 2);                             /* compressor: pointwise chunked */
    put_u16(p + 2, 0);                             /* coder: arithmetic */
    p[4] = 2; p[5] = 2;                            /* LASzip 2.2.0 */
    put_u16(p + 6, 0);
    put_u32(p + 8, 0);                             /* options */
    put_u32(p + 12, LAZ_CHUNK_SIZE);
    put_u64(p + 16, UINT64_MAX);                   /* number of special EVLRs: -1 */
    put_u64(p + 24, UINT64_MAX);                   /* offset of special EVLRs: -1 */
    put_u16(p + 32, 1);                            /* one item: */
    put_u16(p + 34, 6);                            /*   POINT10 */
    put_u16(p + 36, LAS_RECORD_SIZE);              /*   20 bytes */
    put_u16(p + 38, 2);                            /*   version 2 */

    if (fwrite(h, 1, sizeof h, w->f) != sizeof h || fwrite(vlr, 1, sizeof vlr, w->f) != sizeof vlr) w->failed = 1;
}

LazWriter *laz_open(const char *path, double scale) {
    if (!(scale > 0)) return NULL;
    LazWriter *w = (LazWriter *)calloc(1, sizeof *w);
    if (!w) return NULL;
    w->scale = scale;
    w->f = fopen(path, "wb");
    if (!w->f) { free(w); return NULL; }
    if (sm_alloc(&w->changed, 64) != 0 || ic_alloc(&w->dx, 2) != 0 || ic_alloc(&w->dy, 22) != 0 ||
        ic_alloc(&w->dz, 20) != 0) {
        sm_free(&w->changed); ic_free(&w->dx); ic_free(&w->dy); ic_free(&w->dz);
        fclose(w->f);
        free(w);
        return NULL;
    }
    write_header(w);                               /* provisional: fixed up in laz_close */
    uint8_t zero[8] = {0};
    if (fwrite(zero, 1, 8, w->f) != 8) w->failed = 1; /* chunk table offset placeholder */
    return w;
}

static void chunk_start(LazWriter *w, const int32_t p[3]) {
    memset(w->first_raw, 0, sizeof w->first_raw);
    put_u32(w->first_raw + 0, (uint32_t)p[0]);
    put_u32(w->first_raw + 4, (uint32_t)p[1]);
    put_u32(w->first_raw + 8, (uint32_t)p[2]);
    w->first_raw[14] = 0x09;                       /* return 1 of 1 */
    enc_reset(&w->enc);
    sm_init(&w->changed);
    ic_init(&w->dx); ic_init(&w->dy); ic_init(&w->dz);
    med_init(&w->mx5); med_init(&w->my5);
    w->last_height = 0;                            /* LASzip starts the height predictor at 0, not at the first z */
    for (int i = 0; i < 3; i++) w->last[i] = p[i];
    w->in_chunk = 1;
}

static void chunk_finish(LazWriter *w) {
    enc_done(&w->enc);
    if (w->enc.failed) { w->failed = 1; return; }
    if (w->n_chunks == w->cap_chunks) {
        size_t cap = w->cap_chunks ? w->cap_chunks * 2 : 64;
        uint32_t *nb = (uint32_t *)realloc(w->chunk_bytes, cap * sizeof(uint32_t));
        if (!nb) { w->failed = 1; return; }
        w->chunk_bytes = nb;
        w->cap_chunks = cap;
    }
    w->chunk_bytes[w->n_chunks++] = (uint32_t)(LAS_RECORD_SIZE + w->enc.n);
    if (fwrite(w->first_raw, 1, LAS_RECORD_SIZE, w->f) != LAS_RECORD_SIZE ||
        fwrite(w->enc.buf, 1, w->enc.n, w->f) != w->enc.n)
        w->failed = 1;
    w->in_chunk = 0;
}

static void encode_point(LazWriter *w, const int32_t p[3]) {
    Enc *e = &w->enc;
    enc_symbol(e, &w->changed, 0);                 /* no attribute differs from the previous point */

    int32_t median = med_get(&w->mx5);
    int32_t diff = (int32_t)((uint32_t)p[0] - (uint32_t)w->last[0]);
    ic_compress(e, &w->dx, median, diff, 1);       /* context 1: "single return" */
    med_add(&w->mx5, diff);

    uint32_t k_bits = w->dx.k;
    median = med_get(&w->my5);
    diff = (int32_t)((uint32_t)p[1] - (uint32_t)w->last[1]);
    ic_compress(e, &w->dy, median, diff, 1 + (k_bits < 20 ? (k_bits & 0xFFFFFFFEu) : 20));
    med_add(&w->my5, diff);

    k_bits = (w->dx.k + w->dy.k) / 2;
    ic_compress(e, &w->dz, w->last_height, p[2], 1 + (k_bits < 18 ? (k_bits & 0xFFFFFFFEu) : 18));
    w->last_height = p[2];

    for (int i = 0; i < 3; i++) w->last[i] = p[i];
}

int laz_add(LazWriter *w, double x, double y, double z) {
    if (!w || w->failed) return -1;
    double s[3] = {x / w->scale, y / w->scale, z / w->scale};
    int32_t p[3];
    for (int i = 0; i < 3; i++) {
        if (!(fabs(s[i]) < 2147483000.0)) { w->failed = 1; return -1; } /* also rejects NaN */
        p[i] = (int32_t)llround(s[i]);
    }
    if (w->count == 0) for (int i = 0; i < 3; i++) w->mn[i] = w->mx[i] = p[i];
    else for (int i = 0; i < 3; i++) {
        if (p[i] < w->mn[i]) w->mn[i] = p[i];
        if (p[i] > w->mx[i]) w->mx[i] = p[i];
    }
    if (w->in_chunk == LAZ_CHUNK_SIZE) chunk_finish(w);
    if (w->in_chunk == 0) chunk_start(w, p);       /* the first point of a chunk is stored raw */
    else { encode_point(w, p); w->in_chunk++; }
    w->count++;
    return w->failed ? -1 : 0;
}

int laz_close(LazWriter *w) {
    if (!w) return -1;
    if (w->in_chunk > 0) chunk_finish(w);

    long table_pos = ftell(w->f);
    uint8_t tab[8];
    put_u32(tab, 0);                               /* chunk table version */
    put_u32(tab + 4, (uint32_t)w->n_chunks);
    if (fwrite(tab, 1, 8, w->f) != 8) w->failed = 1;
    if (w->n_chunks > 0) {                         /* the chunk sizes, arithmetic-coded (each predicted by the previous) */
        IntComp ic;
        Enc e;
        memset(&e, 0, sizeof e);
        if (ic_alloc(&ic, 2) == 0) {
            enc_reset(&e);
            ic_init(&ic);
            for (size_t i = 0; i < w->n_chunks; i++)
                ic_compress(&e, &ic, i ? (int32_t)w->chunk_bytes[i - 1] : 0, (int32_t)w->chunk_bytes[i], 1);
            enc_done(&e);
            if (e.failed || fwrite(e.buf, 1, e.n, w->f) != e.n) w->failed = 1;
        } else w->failed = 1;
        ic_free(&ic);
        free(e.buf);
    }

    if (table_pos < 0) w->failed = 1;
    if (!w->failed) {                              /* go back and fill in what we did not know at the start */
        uint8_t off[8];
        put_u64(off, (uint64_t)table_pos);
        if (fseek(w->f, POINT_DATA_OFFSET, SEEK_SET) != 0 || fwrite(off, 1, 8, w->f) != 8) w->failed = 1;
        if (fseek(w->f, 0, SEEK_SET) != 0) w->failed = 1;
        else write_header(w);
    }
    int rc = w->failed ? -1 : 0;
    if (fclose(w->f) != 0) rc = -1;

    sm_free(&w->changed);
    ic_free(&w->dx); ic_free(&w->dy); ic_free(&w->dz);
    free(w->enc.buf);
    free(w->chunk_bytes);
    free(w);
    return rc;
}

int save_laz(const Vec3 *pts, size_t n, const char *path) {
    if (n == 0) return -1;
    char tmp[1100];
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    LazWriter *w = laz_open(tmp, 0.001);
    if (!w) return -1;
    int bad = 0;
    for (size_t i = 0; i < n && !bad; i++) bad = laz_add(w, pts[i].x, pts[i].y, pts[i].z);
    if (laz_close(w) != 0) bad = 1;
    if (bad) { remove(tmp); return -1; }
    return plat_rename_replace(tmp, path);
}
