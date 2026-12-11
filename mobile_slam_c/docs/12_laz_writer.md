# 12: Writing a LAZ file (`laz.c`)

```
figure: laz layout
```

## What LAZ is

A **LAS** file is a header followed by a long list of fixed-size point records: for our points, 20 bytes each, of which only 12 (x, y, z as 32-bit integers) carry information. A **LAZ** file is the same thing with the records compressed by the **LASzip** scheme. Every LiDAR viewer (YellowScan CloudStation, CloudCompare, QGIS) reads it, and the files are several times smaller, which matters when the scanner stores hours of data.

| file | what it stores | size for the simulated room (180,936 points) |
|---|---|---|
| `map.las` | 20 bytes per point | 3,618,947 bytes |
| `map.laz` | the same points, compressed | 903,233 bytes (**4.0x smaller**) |

Nothing is lost: LAZ is **lossless**. A reader gets back exactly the same integers.

**Why write our own?** The existing project builds with only `gcc` and `make`. The usual way to write LAZ is the LASzip library, which would be one more thing to install on the Pi. `laz.c` is a few hundred lines and needs nothing. The cost is that it must match the LASzip format *exactly*, which is why it is checked against an independent decoder (the end of this chapter).

---

# Part A: the idea, from first principles

## 1. Predict, and store only the surprise

Consecutive points in a scan are close together. If the last x was 1000 mm and you can predict the next one will be near 1010, then storing "1012" is wasteful: store "+2 off my guess" instead. Small numbers need few bits.

```
figure: predict and code
```

LASzip predicts **x and y** from the *median of the last five steps* (a median ignores one-off jumps) and **z** from the previous z. The difference between the real value and the prediction is the **corrector**. The decoder makes the identical prediction, adds the corrector back, and recovers the value exactly.

## 2. Spend fewer bits on likely things (arithmetic coding)

Suppose a coin lands heads 90% of the time. "Heads" carries little information and ought to cost far less than one bit. **Arithmetic coding** does that by treating the whole message as one number between 0 and 1:

1. Start with the interval [0, 1).
2. For each symbol, shrink the interval to the slice that symbol owns. Heads owns the bottom 90%, tails the top 10%.
3. At the end, send any number inside the final interval. The narrower the interval, the more digits it needs.

Encoding heads, heads, tails: [0, 1) → [0, 0.9) → [0, 0.81) → [0.729, 0.81). The final interval is 0.081 wide, so about −log₂(0.081) ≈ 3.6 bits are needed. That is more than three fair flips would cost, because the tails was a surprise. But the likely outcomes are cheap: ten heads in a row narrow the interval only to 0.9¹⁰ ≈ 0.35, which costs about 1.5 bits in total.

A real coder uses whole numbers instead of fractions. `laz.c` keeps two 32-bit integers, `base` (the bottom of the interval) and `length` (its width). When `length` gets too small it **renormalises**: it ships the top byte of `base` to the output and multiplies both by 256, so the precision never runs out.

## 3. Learn the probabilities as you go (adaptive models)

How likely is each corrector size? Nobody told the coder, so it counts. A **model** keeps a tally of how often each symbol has appeared and uses the tallies as probabilities, updating them as it goes. The decoder does the same counting, so both sides always agree without ever sending a table.

---

# Part B: the code

## The arithmetic coder

```c
// laz.c, lines 43-48
typedef struct {
    uint8_t *buf;
    size_t n, cap;
    uint32_t base, length;
    int failed;
} Enc;
```

`buf` collects the output bytes (it grows as needed); `base` and `length` are the interval.

```c
// laz.c, lines 68-72
static void enc_carry(Enc *e) {
    size_t i = e->n;
    while (i > 0 && e->buf[i - 1] == 0xFF) { e->buf[i - 1] = 0; i--; }
    if (i > 0) e->buf[i - 1]++;
}
```

Sometimes adding to `base` overflows 32 bits. That means a **carry** into bytes already written, exactly like carrying a 1 in long addition. `enc_carry` walks backwards, turning each `0xFF` into `0x00` until it finds a byte it can add 1 to.

```c
// laz.c, lines 182-198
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
```

This is the heart of it. `dist[sym]` is the start of this symbol's slice of the interval and `dist[sym + 1]` the start of the next one, both scaled to 2¹⁵. The two multiplications move `base` up to the slice and shrink `length` to its width. Then the model learns (`++m->cnt[sym]`) and every so often `sm_update` recomputes the slices from the tallies.

> **C lesson: unsigned 32-bit arithmetic wraps around, on purpose.**
>
> `uint32_t` arithmetic is modulo 2³²: `0xFFFFFFFF + 1` is `0`. The coder **relies** on this to notice carries: `init_base > e->base` after an addition can only happen if the sum wrapped. For *signed* integers an overflow is undefined behaviour, so the corrector is computed as `(int32_t)((uint32_t)real - (uint32_t)pred)`: do the subtraction in unsigned (where wrapping is defined), then reinterpret the bits as signed.

## Coding a number: `ic_compress`

```c
// laz.c, lines 255-279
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
```

A corrector `c` is sent in two parts:

1. **`k`, the number of bits it needs** (the loop `while (c1) { c1 >>= 1; k++; }` counts them). `k` is coded with an adaptive model, so the common sizes cost under a bit.
2. **The bits themselves.** The top few go through another adaptive model; any bits below the top 8 are practically random, so they go raw through `enc_bits`.

The small details (`c - 1` for positive values, `+ (2^k - 1)` for negative ones) pack the interval [−(2ᵏ−1), 2ᵏ] into exactly k bits with no wasted code. They must match LASzip to the letter, or no other program can read the file.

The contexts matter too. The x model is selected by "single return"; the y model by *how many bits x just needed*; the z model by the average of both. A big x step usually means a big y step, so each model sees a more uniform diet and predicts better.

## The streaming median

```c
// laz.c, lines 286-313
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
```

`Med5` keeps the last five steps roughly sorted without ever sorting them, and `med_get` returns the middle one. It is a streaming median: cheap enough to run per point, and, unlike an average, one wild step does not drag it.

## Chunks

```c
// laz.c, lines 416-429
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
```

Every 50,000 points the coder starts over: all models reset, the median resets, and the **first point is stored raw**. Costs a little compression, but gives two benefits: a reader can decode any chunk by itself, and the writer needs memory for only one chunk, however long the recording.

Notice `w->last_height = 0;` The z predictor starts at 0, *not* at the first point's z. That looks like a bug and is not: it is what LASzip does, and the first test against the independent decoder is what proved it.

```c
// laz.c, lines 470-488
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
```

`laz_add` converts metres to 1 mm integers (refusing anything that would not fit in 32 bits instead of silently wrapping), tracks the bounding box for the header, closes a full chunk, and encodes the point.

## The header and the VLR

```c
// laz.c, lines 347-394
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
```

`write_header` builds the 227-byte LAS header and a **VLR** (variable length record), a labelled block following it. Setting bit 7 of the point format byte (`0x80`) announces "compressed". The VLR, with the user id `laszip encoded` and record id 22204, holds a 40-byte description telling a reader which compressor, which item format (`POINT10`, version 2) and which chunk size were used. Readers find it by that label.

> **C lesson: writing a binary file layout byte by byte.**
>
> There are no structs here; the header is a `uint8_t h[227]` array zeroed with `memset`, and each field is placed at its documented offset by small helpers such as `put_u32(h + 96, ...)`. The helpers write the lowest byte first (**little-endian**, as LAS requires), so the file is correct on any CPU. Doing it by explicit offset instead of overlaying a `struct` avoids compiler padding and byte-order surprises. The LAS writer in `output.c` does the same.

## Closing the file

```c
// laz.c, lines 490-532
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
```

At the end, the last chunk is flushed, then the **chunk table** is written: the byte size of every chunk (itself arithmetic-coded, each predicted by the previous one). Only now is the table's position known, so the code **seeks back** to the start of the point data and fills in the 8-byte pointer, and rewrites the header with the final point count and bounding box. This is why nothing is readable until `laz_close` returns, and why `save_laz` writes to a temporary name and renames at the end.

---

# Part C: how it was checked

A format written from specification can be wrong in ways that never show up in your own reader. So `tests/verify_laz.py` decodes the output with **laspy and lazrs**, a separate implementation written by other people, and demands that every integer match.

| pattern | what it is | smaller than LAS |
|---|---|---|
| 0 | small random steps (a smooth scan) | 8.6x |
| 1 | uniformly random over ±500 m (worst case) | 2.6x |
| 2 | scan-like rings with noise and jumps | 10.8x |
| 3 | extreme steps up to the 32-bit limit | 2.0x |

Each pattern was tried with 1, 2, 3, 5, 100, 49,999, 50,000, 50,001, 100,000, 123,457 and 250,000 points (the sizes around 50,000 test the chunk boundary): **44 files, every coordinate identical**. The program's own `test_laz_file_layout` also checks the header, VLR, chunk table pointer and chunk count, that a coordinate too large for 32 bits is refused, and that no `.tmp` file is left behind.

The simulated room's map compresses to about 5 bytes per point (903,233 bytes for 180,936 points). That is less than the 8 to 10 times of patterns 0 and 2 because the map points come out of a hash table in scrambled order, not in the order the scanner measured them, and predicting from the previous point works best when neighbours are neighbours. The compressed size is a property of the data, not a fault in the writer.

On the PC the writer handles about 3 million points per second; the speed on a Pi has not been measured.

## Limits worth knowing

- Only x, y, z are stored: no intensity, return number, time or colour.
- Resolution is fixed at 1 mm and the coordinate offset at 0, so coordinates must stay within ±2,147 km of the origin (they do: the origin is where the scanner started).
- The file has been decoded by laspy/lazrs only. **It has not yet been opened in YellowScan CloudStation.** It follows the same layout LAStools and LASzip write (LAS 1.2, point format 0, LASzip 2.2 chunked, chunk size 50,000), so it should open; if it does not, the error message is the clue.
