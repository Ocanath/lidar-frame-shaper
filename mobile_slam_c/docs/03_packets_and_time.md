# 03: Packets, bits, and clocks (`packets.c`, `timesync.c`, `recording.c`)

---

# Part A: `packets.h` and `packets.c`

Turns raw bytes from the network into numbers. This is the most "embedded" file in the project.

> **C lessons in this file.** This is the first real source file, so it leans on the basics. Keep chapter 02 open:
>
> | C idea | Chapter | Where you meet it here |
> |---|---|---|
> | bytes, hex, shifts, masks, little-endian, sign extension | 02 section 7 | the byte readers, the motor angle |
> | pointers into an array, `const` | 02 sections 1 and 2 | `data + b * BLOCK_LEN` |
> | `struct`, `.` and `->` | 02 section 3 | `LidarPacket` |
> | `#define`, `static`, headers | 02 sections 5 and 6 | the top of `packets.h` |
> | returning a status, writing results through a pointer | 02 section 1 | `decode_lidar_packet` |
> | file input/output | new, below | `recording.c` |


## The packet at a glance

A *modified* packet (the ones your `lidar_frame_parser` forwards) is:

```
 12 blocks of 103 bytes                                   footer
┌─────────────────────────────────────────────────┐ ┌────────────┐
│ block 0 │ block 1 │ ...                │ block 11│ │ 6 bytes    │  = 12×103 + 6 = 1242
└─────────────────────────────────────────────────┘ └────────────┘

one block (103 bytes):
 byte 0,1   0xFF 0xEE        "start of block" marker
 byte 2,3   azimuth          unsigned 16-bit, little-endian, units of 0.01 degree
 byte 4,5,6 motor angle      signed 24-bit, little-endian, Q14 radians   <- added by YOUR parser
 byte 7..102  32 channels × 3 bytes: [distance low][distance high][reflectivity]
```

The original VLP-16 block is 100 bytes (no motor angle); your parser inserts 3 bytes, so 100 → 103. The footer holds a 4-byte timestamp, 1 byte return mode, 1 byte sensor model.

## The header: `packets.h`

A header declares **what a module offers**; other files `#include` it. The `#ifndef PACKETS_H ... #endif` wrapper (an *include guard*) stops the header being processed twice if two files both include it.

```c
#define LIDAR_PACKET_LEN 1242
#define N_BLOCKS 12
#define BLOCK_LEN 103
#define FOOTER_OFFSET (N_BLOCKS * BLOCK_LEN) /* 1236 */
#define CHANNELS_PER_BLOCK 32
#define MAX_POINTS_PER_PACKET (N_BLOCKS * CHANNELS_PER_BLOCK) /* 384 */
#define IMU_PACKET_LEN 36
```

`#define` makes a *macro*: the preprocessor replaces the name with its text before compiling. These describe the packet layout shown above. A packet can contain at most 12 × 32 = 384 points, so we can use a **fixed-size** array for the output and never need `malloc` while decoding (important for code that runs 750 times a second).

> **C lesson: why these constants have parentheses, and why `2.0` not `2`.**
>
> `#define` pastes text, it does not calculate. `FOOTER_OFFSET` is defined as `(N_BLOCKS * BLOCK_LEN)` with the brackets because of where it might be used. Without them, `x / FOOTER_OFFSET` would expand to `x / N_BLOCKS * BLOCK_LEN`, which is `(x / 12) * 103`, not `x / 1236`. The rule: **wrap every macro that contains an operator in parentheses**.
>
> Numbers written in the source have a type too. `2` is an `int`; `2.0` is a `double`; `55.296` is a `double`; `1e-6` is a `double` written in scientific notation (1 × 10⁻⁶). In `BLOCK_PERIOD_US (2.0 * SEQ_PERIOD_US)` the `2.0` makes the whole expression floating-point. Writing `2 * SEQ_PERIOD_US` would give the same answer here (the `int` 2 is converted to `double` automatically), but writing `1 / 2` anywhere in C is `0`, so the habit of typing `.0` on every floating-point constant protects you.


```c
#define SEQ_PERIOD_US 55.296
#define LASER_PERIOD_US 2.304
#define BLOCK_PERIOD_US (2.0 * SEQ_PERIOD_US) /* a block = 2 sequences = 110.592 us */
```

The VLP-16 has 16 lasers. It fires them one after another, 2.304 µs apart. After all 16 have fired it pauses to recharge; the whole cycle (a **firing sequence**) repeats every 55.296 µs. One block holds **two** sequences (hence 32 channels: channels 0–15 are the first sequence, 16–31 the second), so a block spans 110.592 µs.

> Note this is *microseconds*. (Your `lidar.cpp` has `BLOCK_INTERVAL_US = 110592`, which is 1000× too large; see the README.)

```c
#define DEFAULT_DIST_UNIT_M 0.002
```

Each distance is a 16-bit integer count. The manual says one count is 2 mm. This is a command-line flag (`--dist-unit`) because the existing viewer code uses 0.01.

```c
typedef struct {
    uint32_t ts_us;                          /* footer timestamp: us since top of the hour (LiDAR clock) */
    int n;                                   /* number of valid points below */
    Vec3 pts[MAX_POINTS_PER_PACKET];         /* points in the LiDAR sensor frame, metres */
    double motor_rad[MAX_POINTS_PER_PACKET]; /* motor angle at each point's block */
    double t_off_s[MAX_POINTS_PER_PACKET];   /* firing time relative to the packet timestamp, seconds */
} LidarPacket;
```

The result container. A `struct` bundles related fields. `uint32_t` is an **unsigned 32-bit integer**: from `<stdint.h>`, it has exactly 32 bits on every machine (plain `int` is only "at least 16"). It returns **parallel arrays** of up to 384 entries (`pts[i]`, `motor_rad[i]`, `t_off_s[i]` all describe point *i*) plus a count `n`. At about 15 KB this struct is large, so the pipeline keeps one and reuses it instead of putting a new one on the stack each time.

> **C lesson: a struct with arrays inside it is big.**
>
> The arrays are part of the struct, not pointed to by it. `Vec3 pts[384]` is 384 × 24 bytes, and the two `double` arrays add 384 × 8 bytes each, so `sizeof(LidarPacket)` is **15,368 bytes** (measured). Two consequences:
>
> - Assigning one (`LidarPacket b = a;`) or passing one by value copies all 15 KB. Hence every function takes a **pointer**: `LidarPacket *out`.
> - Declaring one as a local variable puts 15 KB on the stack. That is allowed, but doing it inside something called 750 times a second is wasteful, which is why `Pipeline` keeps a single scratch `LidarPacket` and reuses it (doc 07).


`ImuSample` is the same idea for the IMU packet.

## The byte readers (lines 9–20)

C has no built-in "read a little-endian number from a byte array". We write four tiny functions:

```c
static inline uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t rd_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
```

- `const uint8_t *p` is a pointer to bytes we promise not to modify. `p[0]` is the first byte, `p[1]` the next.
- **Little-endian** means the *first* byte is the least significant. The bytes `[0x28, 0x23]` represent `0x2328 = 9000`, not `0x2823`. You get it by `0x28 + 0x23 × 256`.
- `p[1] << 8` shifts left by 8 bits, which multiplies by 256. `|` (bitwise OR) merges the two halves, because their bits do not overlap.
- The `(uint32_t)` casts matter. In C, a `uint8_t` is promoted to `int` before shifting, and shifting a value into the top bit of a *signed* `int` is undefined behaviour. Casting to `uint32_t` first keeps everything unsigned and well defined.
- `static` makes the function private to this file; `inline` is a hint that the compiler may paste the body into the caller.

Why not just cast the buffer to a struct and read the fields directly? Two reasons that bite embedded programmers constantly: the CPU may require aligned reads (an unaligned 32-bit load crashes on some ARM cores), and the byte order of the CPU might not match the wire format. Assembling numbers byte by byte is always correct on every machine.

> **C lesson: trace `rd_u16` by hand.** Give it the two bytes `{0x28, 0x23}`:
>
> | Step | Expression | Value |
> |---|---|---|
> | first byte | `p[0]` | `0x28` (40) |
> | second byte | `p[1]` | `0x23` (35) |
> | move second byte up 8 bits | `p[1] << 8` | `0x2300` (8960) |
> | merge | `p[0] | (p[1] << 8)` | `0x2328` (9000) |
> | cut back to 16 bits | `(uint16_t)(...)` | `0x2328` |
>
> Each hex digit is 4 bits, so `<< 8` moves a value two hex digits left. The cast at the end tells the compiler "I know the expression is an `int`; I want only the low 16 bits". `examples/ex18_bytes.c` (chapter 02) is a complete program you can run that does exactly this.


```c
static inline float rd_f32(const uint8_t *p) {
    uint32_t bits = rd_u32(p);
    float f;
    memcpy(&f, &bits, sizeof f); /* reinterpret the 32 bits as an IEEE float (the legal way in C) */
    return f;
}
```

The IMU sends `float`s. We read the 32 bits as an integer, then ask `memcpy` to copy those same 32 bits into a `float` variable, with no conversion of the *value*. (Writing `*(float *)&bits` is the tempting shortcut, but it breaks the language's aliasing rules and can miscompile; `memcpy` is the correct tool, and the compiler turns it into a single instruction.)

> **C lesson: why not just cast the pointer?** The tempting way to turn 4 bytes into a float is:
>
> ```c
> /* sketch: do NOT do this */
> float f = *(float *)&bits;     /* tell the compiler "treat this uint32_t's memory as a float" */
> ```
>
> It looks harmless, but C forbids reading a variable through a pointer of the wrong type (the **strict aliasing rule**). A compiler is allowed to assume it never happens, and may then reorder or remove the code. The result is a bug that appears only at some optimisation levels. `memcpy` copies the raw bytes between two variables of *the right types*, which is always legal, and compilers recognise the pattern and emit a single move instruction, so it costs nothing.


## The constant table (line 7)

```c
static const double VERT_ANGLES_DEG[16] = {-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15};
```

Laser *i* always points at a fixed up/down angle ("elevation"). They are interleaved (−15, +1, −13, …) for optical reasons. `static const` means "private to this file and never modified", so the compiler can place it in read-only memory (flash, on a microcontroller).

## `pymod` (lines 22–26)

```c
static double pymod(double a, double b) {
    double r = fmod(a, b);
    return r < 0 ? r + b : r;
}
```

We need "remainder that is always in [0, b)". C's `fmod(-0.2, 360)` gives `-0.2` (it keeps the sign of the first argument), but for angles we want `359.8`. So if the result is negative, add `b`. (It is named after Python's `%`, which behaves this way.)

> **C lesson: `%` does not work on floating-point numbers.**
>
> The `%` operator only accepts integers (chapter 01). For `double`s the library function `fmod(a, b)` from `<math.h>` does the same job, with the same "sign follows the first argument" rule. On Linux, programs that call maths functions must also be linked with `-lm` (you saw it in the compile flags). The `r < 0 ? r + b : r` is the *conditional operator*: "if `r` is negative then `r + b`, otherwise `r`".


## `decode_lidar_packet` (lines 28–79), line by line

```c
int decode_lidar_packet(const uint8_t *data, size_t len, double dist_unit, LidarPacket *out) {
    if (len != LIDAR_PACKET_LEN) return 0;
```

The function returns `1` for success and `0` for failure (C has no exceptions; the return value is how errors are reported). `out` is a pointer to a `LidarPacket` that the caller provides; we **fill it in** instead of returning a big struct. Defensive check first: UDP delivers whatever arrives, and a wrong-length datagram is garbage. The caller counts it as a bad packet instead of crashing.

> **C lesson: error handling without exceptions.**
>
> C has no `try` / `except`. A function reports failure through its **return value**, and the caller must check it. Three conventions you will see in this project and everywhere else:
>
> | Convention | Example | Meaning |
> |---|---|---|
> | return `1` for success, `0` for failure | `decode_lidar_packet`, `lin_solve` | "did it work?" |
> | return a pointer, `NULL` on failure | `fopen`, `recorder_open`, `malloc` | "do I have an object?" |
> | return a count or index, `-1` for "none" | `kd_nearest` | "which one, if any?" |
>
> The standard library also has `perror("what failed")`, which prints your message followed by the operating system's reason for the last failure. **Ignoring a return value is the most common way C programs go wrong.** Many compilers can warn about it; the habit costs one `if` per call.


```c
for (int b = 0; b < N_BLOCKS; b++) {
    const uint8_t *blk = data + b * BLOCK_LEN;
    valid[b] = (blk[0] == 0xFF && blk[1] == 0xEE);
    any_valid |= valid[b];
    az[b] = rd_u16(blk + 2) * 0.01; /* degrees */
```

For each of the 12 blocks: `data + b * BLOCK_LEN` is **pointer arithmetic**: it points `b × 103` bytes past the start, i.e. at the start of block `b`. Then:

> **C lesson: pointer arithmetic, with numbers.**
>
> `data` points at byte 0 of the packet. Because `data` is a `const uint8_t *` (one byte per element), `data + b * BLOCK_LEN` is simply "byte number `b × 103`":
>
> | Block `b` | `blk` points at byte | `blk[0], blk[1]` marker | `blk[2], blk[3]` azimuth | `blk[4..6]` motor angle |
> |---|---|---|---|---|
> | 0 | 0 | 0, 1 | 2, 3 | 4, 5, 6 |
> | 1 | 103 | 103, 104 | 105, 106 | 107 to 109 |
> | 11 | 1133 | 1133, 1134 | 1135, 1136 | 1137 to 1139 |
>
> Nothing is copied: `blk` is a *window* onto the same memory, and indexing `blk[2]` is the same as `data[b * 103 + 2]`. Also notice `valid[b] = (...)` and `any_valid |= valid[b]`: `valid` is an array of `int` flags, one per block, and `|=` is "OR into", the same shape as `+=`.


- The marker check. A bad block (the parser writes zeros for those) is simply skipped later. `any_valid |= valid[b]` accumulates "at least one block is valid" using OR.
- The azimuth is the 16-bit value at bytes 2–3, in hundredths of a degree: `9000` → `90.00°`.

```c
int32_t raw = (int32_t)(blk[4] | (blk[5] << 8) | (blk[6] << 16));
if (raw & 0x800000) raw -= 0x1000000; /* sign-extend 24 -> 32 bits */
motor[b] = raw / 16384.0;             /* Q14 fixed point -> radians */
```

The motor angle is a 24-bit number, so three bytes combined with shifts of 0, 8 and 16.

*Sign extension.* A 24-bit signed number uses its top bit (bit 23, mask `0x800000`) as the sign. The computer holds it in a 32-bit int, which does not know the top bit of the 24-bit field was a sign. So if bit 23 is set we subtract 2²⁴ (`0x1000000`) to get the right negative value. Example: bytes `00 E0 FF` → `0xFFE000` → bit 23 is set → `0xFFE000 − 0x1000000 = −8192`.

*Q14 fixed point.* The angle is stored as an integer meaning "radians × 2¹⁴". Dividing by 16384 converts back: `16384 → 1.0 rad`. The MCU does this so it needs no floating point. Angles span ±π, i.e. ±51,472 counts, comfortably inside 24 bits.

```c
out->ts_us = rd_u32(data + FOOTER_OFFSET);
```

Bytes 1236–1239 are the LiDAR's timestamp: microseconds since the top of the current hour. `out->ts_us` is how you reach a field through a pointer (`->` is "follow the pointer, then take the field").

> **C lesson: `.` versus `->`.**
>
> `out` is a *pointer* to a `LidarPacket`, so its fields are reached with `->`. If you had a `LidarPacket` *variable* instead you would use `.`:
>
> ```csnip
> LidarPacket pkt;           /* a variable: use .   */
> pkt.n = 0;
>
> LidarPacket *out = &pkt;   /* a pointer: use ->   */
> out->n = 0;                /* shorthand for (*out).n = 0 */
> ```
>
> Chained, `out->pts[n].x` reads: follow `out`, take the array `pts`, element `n`, field `x`. Pick the operator by looking at the *left-hand side*: variable gets `.`, pointer gets `->`.


```c
for (int b = 0; b < N_BLOCKS - 1; b++) step[b] = pymod(az[b + 1] - az[b], 360.0);
step[N_BLOCKS - 1] = step[N_BLOCKS - 2];
for (int b = 0; b < N_BLOCKS; b++) az2[b] = pymod(az[b] + step[b] / 2.0, 360.0);
```

Each block records the azimuth of its **first** sequence only, but its second sequence fires 55 µs later, when the sensor has turned a bit more (the sensor spins at 10 revolutions/s = 3600°/s, so 0.2° per 55 µs). We estimate that by taking half the angle difference to the next block.

- `step[b]` = how far the azimuth advances from block `b` to block `b+1` (11 values). `pymod(..., 360)` fixes the wrap (from 359.8° to 0.2° gives +0.4°, not −359.6°).
- The last block has no next block, so reuse the previous step.
- `az2[b]` = block azimuth + half a step, wrapped to 0–360.

```c
double cos_el[16], sin_el[16];
for (int l = 0; l < 16; l++) {
    cos_el[l] = cos(DEG2RAD(VERT_ANGLES_DEG[l]));
    sin_el[l] = sin(DEG2RAD(VERT_ANGLES_DEG[l]));
}
```

The cosine and sine of the 16 elevation angles, computed once per packet and then looked up 384 times. This is the "precompute once, look up later" trick as a lookup table in firmware.

```c
int n = 0;
for (int b = 0; b < N_BLOCKS; b++) {
    if (!valid[b]) continue;
    const uint8_t *ch = data + b * BLOCK_LEN + 7;
    for (int c = 0; c < CHANNELS_PER_BLOCK; c++) {
        double dist = rd_u16(ch + 3 * c) * dist_unit;
        if (!(dist > 0)) continue; /* 0 = no return */
```

Loop over every channel of every valid block. `ch` points at byte 7 of the block (the start of the 32 channels), and channel `c` lives at `ch + 3*c` (three bytes each). Distance = the 16-bit value (low byte, then high byte) × 0.002 m. A distance of 0 means "no return" (nothing was hit), so `continue` skips to the next channel. The third byte of each channel (reflectivity) is ignored; the mapper only needs geometry.

> **C lesson: `/` and `%` together split a number, and `continue` skips a pass.**
>
> `seq = c / 16` and `laser = c % 16` use integer division and remainder (chapter 01) to turn one number 0..31 into two:
>
> | `c` | `c / 16` (`seq`) | `c % 16` (`laser`) |
> |---|---|---|
> | 0 | 0 | 0 |
> | 15 | 0 | 15 |
> | 16 | 1 | 0 |
> | 31 | 1 | 15 |
>
> `if (!(dist > 0)) continue;` jumps straight to the next `c` without running the rest of the loop body. It is written `!(dist > 0)` rather than `dist <= 0` so that a `NaN` (not-a-number), for which every comparison is false, is also skipped.


```c
int seq = c / 16, laser = c % 16;
double azr = DEG2RAD(seq == 0 ? az[b] : az2[b]);
```

Channel numbers 0..31: `seq` is 0 for the first 16 and 1 for the next 16 (integer division), and `laser` counts 0..15 twice (remainder). Channels in sequence 0 use the block's azimuth, sequence 1 uses the interpolated `az2`.

```c
out->pts[n] = v3(dist * cos_el[laser] * sin(azr), dist * cos_el[laser] * cos(azr), dist * sin_el[laser]);
```

**Spherical to Cartesian.** The sensor says "distance `d`, up/down angle `el`, around angle `az`". Converting to x/y/z:

- `d·cos(el)` is the distance projected onto the horizontal plane;
- split that into x and y with `sin(az)` and `cos(az)` (the VLP convention measures azimuth clockwise from +y);
- `d·sin(el)` is the height.

`v3(x, y, z)` builds a `Vec3` (doc 04).

```c
out->motor_rad[n] = motor[b];
out->t_off_s[n] = (b * BLOCK_PERIOD_US + seq * SEQ_PERIOD_US + laser * LASER_PERIOD_US) * 1e-6;
n++;
```

The motor angle belongs to a whole *block*, so every point from the block copies it. The firing time of this shot **relative to the packet timestamp** is: block number × 110.592 µs + sequence × 55.296 µs + laser × 2.304 µs, converted to seconds with `* 1e-6`. This per-point time is what later makes **deskewing** possible. `n++` advances the output index, so `n` ends up counting only the real points (that is the "mask" the Python version built from a boolean table).

```c
out->n = n;
return n > 0;
```

Store the count. If the packet contained no real returns the function reports failure.

## `lidar_to_base` (lines 90–99)

```c
Mat3 link = mat3_mul(mat3_rot_y(SLAM_PI / 2), mat3_rot_z(SLAM_PI / 2));
Mat3 m = mat3_mul(link, mat3_rot_z(zadjust_rad));
```

`mat3_rot_z(a)` is the standard matrix that rotates a vector by angle `a` (radians) around the z axis, counter-clockwise when looking down from +z. `mat3_rot_y` is the same idea around y. The VLP-16 is bolted onto your motor plate on its side. The fixed rotation `link` re-labels the sensor's axes to the base's axes. It is the same as `lidar_link_rot` in your OpenGL viewer so both programs agree. Multiplying it out (I checked by hand and in a unit test) gives a pure re-labelling:

```
lidar (x, y, z)  ->  base (z, x, y)
```

So the sensor's spin axis (its z) becomes the base's **x** axis: the 360° fan the VLP-16 draws lies in the base's *y-z* (vertical) plane. That is why this scanner paints a *vertical* slice and relies on the motor to turn the slice about the vertical axis. `zadjust_rad` is the optional small fudge angle from your viewer.

```c
for (size_t i = 0; i < n; i++) {
    Vec3 q = mat3_apply(&m, pts[i]);
    double c = cos(motor_rad[i]), s = sin(motor_rad[i]);
    out[i] = v3(c * q.x - s * q.y, s * q.x + c * q.y, q.z); /* spin about z by the motor angle */
}
```

For every point: apply the mount rotation (`mat3_apply(&m, p)` is matrix × vector; the `&` passes the matrix's address so it is not copied), then the **motor** rotation about the base z axis, different for each point because each has its own motor angle. That is the `rot_z` matrix written out: new x = `c·x − s·y`, new y = `s·x + c·y`, z unchanged. Together the two steps are exactly your viewer's `R = Rz(motor) · lidar_link_rot · Rz(zadjust)`. (`size_t` is the standard unsigned type for sizes and array indices.)

> **C lesson: `&m` and `const Mat3 *`.**
>
> `mat3_apply(&m, pts[i])` passes the **address** of the matrix `m` (72 bytes) instead of copying it for each of up to 150,000 points a scan. The function's parameter is declared `const Mat3 *m`, which is a promise that it only reads the matrix. In the loop, `size_t i` is the index type for arrays (unsigned, as wide as a pointer), so `i < n` compares like with like.


## `decode_imu_packet` (lines 81–88)

```c
out->seq = rd_u32(data);
out->t_us = rd_u64(data + 4);
out->accel = v3(rd_f32(data + 12), rd_f32(data + 16), rd_f32(data + 20));
out->gyro_dps = v3(rd_f32(data + 24), rd_f32(data + 28), rd_f32(data + 32));
```

The IMU packet is 36 bytes with fixed offsets:

| bytes | field | type |
|---|---|---|
| 0–3 | `seq` | u32 |
| 4–11 | `t_us` | u64 (microseconds since `bmi088_test` started) |
| 12–23 | `ax ay az` | three 32-bit floats, **m/s²** |
| 24–35 | `gx gy gz` | three 32-bit floats, **degrees/s** |

It has to match the C struct in `udp_stream.h`, which is declared `#pragma pack(1)`. Without `pack(1)` a C compiler would insert padding bytes (to align the 64-bit field) and the layout would not match. We read each field at its explicit offset, so padding rules do not matter on our side.

> **C lesson: struct padding.**
>
> The compiler may insert unused **padding** bytes inside a struct so that each field starts at an address it likes (a 64-bit field on a multiple of 8). That changes the struct's size from what you might add up by hand, which is deadly when the layout must match a wire format. `#pragma pack(1)` tells the compiler "no padding". You can see the effect:
>
> ```c
> /* ex30_padding.c */
> #include <stdio.h>
> #include <stdint.h>
>
> struct Padded { uint32_t seq; uint64_t t_us; };      /* 4 + 8, but 8-aligned */
>
> #pragma pack(push, 1)
> struct Packed { uint32_t seq; uint64_t t_us; };      /* exactly 4 + 8 */
> #pragma pack(pop)
>
> int main(void)
> {
>     printf("padded: %zu bytes, packed: %zu bytes\n", sizeof(struct Padded), sizeof(struct Packed));
>     return 0;
> }
> ```
>
> ```text
> padded: 16 bytes, packed: 12 bytes
> ```
>
> (That is the result on 64-bit PCs and 64-bit Raspberry Pi systems; on some 32-bit targets the padded size differs, which is one more reason this project assembles every number from bytes at explicit offsets rather than casting to a struct.)


---

# Part B: `timesync.h` and `timesync.c`

## The problem

There are three clocks involved:

- the **LiDAR's** clock (microseconds since the top of the hour, resets every 3600 s),
- the **IMU program's** clock (microseconds since `bmi088_test` was launched),
- the **Pi's** own clock (`plat_now_s()`, a monotonic clock; see doc 07).

Nothing synchronises them. To say "the IMU reading happened 3 ms before this laser shot" we must convert both into one timeline, the Pi's.

## The idea

Each packet carries "my clock said `remote_us` when this was made". The Pi also notes `rx_s`, "my clock said this when it arrived". So:

```
raw_offset = rx_s − remote_s          (local time minus remote time)
```

If the network were instant and constant, `raw_offset` would be the same for every packet, and `local_time = remote_time + offset`. Real networks (and a busy Pi) add a **variable delay**: some packets arrive 1 ms late, some 20 ms late. Delay can only make a packet look *later*, never earlier. So the *smallest* `raw_offset` we have ever seen is the one from the least-delayed packet, and it is the best estimate.

## The struct

```c
typedef struct {
    int64_t wrap_us;   /* the remote counter wraps at this value (0 = it never wraps) */
    double leak;       /* how fast the offset estimate may rise (fraction of the gap per packet) */
    int64_t epoch;     /* how many times the counter has wrapped so far */
    int has_last;
    int64_t last;      /* previous raw remote timestamp, for wrap detection */
    int has_offset;
    double offset;     /* local_time = remote_time + offset */
} ClockSync;
```

All the memory of one clock lives in one struct. Python used `None` for "no value yet"; C has no such thing for numbers, so we pair each optional value with a flag (`has_last`, `has_offset`). The pipeline owns **two** of these, one per device. `clocksync_init` sets every field to a known starting value: in C, a local variable holds *garbage* until you assign it.

> **C lesson: "no value yet" and big literals.**
>
> Python can use `None`; C numbers always hold *something*. Pairing a value with a flag (`has_offset`, `has_last`) is the standard answer, and an `init` function sets every field so no field starts as leftover garbage.
>
> Integer literals have types too. `3600000000` is more than 2,147,483,647, the largest 32-bit `int`, so in `pipeline.c` it is written **`3600000000LL`**: the `LL` suffix makes it a `long long` (64-bit) constant. `ULL` means unsigned 64-bit, `1e-6` and `2e-4` are `double`s. A literal that does not fit its type is a quiet bug, so big numbers get suffixes.
>
> | Suffix | Type of the literal |
> |---|---|
> | none | `int` (or bigger if it will not fit) |
> | `U` | `unsigned int` |
> | `LL` | `long long` (at least 64-bit) |
> | `ULL` | `unsigned long long` |
> | `f` (e.g. `1.5f`) | `float` instead of `double` |


## `clocksync_to_local` (lines 13–46)

```c
double remote_s = (double)remote * 1e-6;
double raw = rx_s - remote_s;       /* offset implied by THIS packet (includes its delay) */
if (!cs->has_offset || raw < cs->offset) {
    cs->offset = raw;               /* a less-delayed packet: trust it immediately */
    cs->has_offset = 1;
} else {
    cs->offset += (raw - cs->offset) * cs->leak; /* otherwise creep upward very slowly */
}
return remote_s + cs->offset;
```

The slow "leak" upward lets the estimate follow real clock drift between the two devices (their crystals run at slightly different speeds). Without it, one freak fast packet would lock the estimate forever. The leak is `2e-4`.

**Worked example.** IMU packet 1: `remote = 5.000 s`, arrives at `100.003 s` → offset `95.003`. Packet 2: `remote = 5.010 s`, arrives `100.020 s` (a 7 ms late one) → raw `95.010` is bigger, so the offset barely moves (`+0.007 × 0.0002`). Returned time: `5.010 + 95.003 ≈ 100.013`. If the packet had been on time (`100.013`), raw would be `95.003` and nothing changes. A **faster** packet, `100.0125`, gives raw `95.0025` which is smaller, so the offset drops immediately.

(`(double)remote` converts the 64-bit integer to a floating-point number. A `double` holds integers exactly up to 2⁵³, about 285 years of microseconds, so nothing is lost.)

> **C lesson: implicit conversions.**
>
> When an expression mixes types, C converts silently: a smaller integer is *promoted* to `int`, an integer combined with a `double` becomes a `double`. In `double d = (double)(remote - cs->last);` the subtraction happens **in 64-bit integers** first (exact), and only the *result* is converted to floating-point. Writing `(double)remote - (double)cs->last` would convert first and subtract second; it gives the same answer here but can lose precision if the two numbers were huge. Where the conversion happens is your decision, and a cast is how you state it.


## The hourly wrap

LiDAR timestamps count up to 3,599,999,999 µs and then restart at 0. Treating that as a jump of −1 hour would wreck the offset, so the code **unwraps** it:

```c
double d = (double)(remote - cs->last);
if (d < -half) {            /* timestamp wrapped (top of the hour) */
    cs->epoch++;
    epoch = cs->epoch;
    cs->last = remote;
} else if (d > half) {      /* late packet from just before the wrap */
    epoch = cs->epoch - 1;
} else {
    cs->last = remote;
}
...
remote += epoch * cs->wrap_us;
```

`epoch` counts completed hours. The final value is `remote_us + epoch × 3.6e9`. The second branch handles UDP re-ordering right at the wrap boundary. `half` is `wrap_us / 2`, so a genuine small step forward or backward never gets mistaken for a wrap. The IMU's clock never wraps, so its `ClockSync` is created with `wrap_us = 0` and skips this whole block.

---

# Part C: `recording.h` and `recording.c`

```c
static const char MAGIC[10] = {'L', 'S', 'L', 'A', 'M', 'R', 'E', 'C', '1', '\n'};
```

A tiny file format: a header string so we can recognise our own files, then repeated records of **1 byte** (which stream), **8 bytes** (a double: arrival time), **2 bytes** (payload length), then the raw bytes. 11 bytes of overhead per datagram. It is byte-for-byte the same as the Python program's format, so a recording made by either program can be replayed by the other (I used this to check the two implementations against each other).

> **C lesson: reading and writing files.**
>
> Files are accessed through a `FILE *` (an opaque type, chapter 02): open, read or write, close. Here is the whole cycle in one program that writes three 3-byte records and reads them back:
>
> ```c
> /* ex19_fileio.c */
> #include <stdio.h>
> #include <stdint.h>
>
> int main(void)
> {
>     const char *path = "ex19_demo.bin";
>
>     FILE *f = fopen(path, "wb");                    /* "wb" = write, binary */
>     if (!f) { perror("fopen"); return 1; }          /* NULL means it failed */
>     for (int i = 0; i < 3; i++) {
>         uint8_t rec[3] = {(uint8_t)i, (uint8_t)(i * 10), 0xFF};
>         if (fwrite(rec, 1, sizeof rec, f) != sizeof rec) { fclose(f); return 1; }
>     }
>     fclose(f);                                      /* flushes data and releases the file */
>
>     f = fopen(path, "rb");                          /* "rb" = read, binary */
>     if (!f) { perror("fopen"); return 1; }
>     uint8_t rec[3];
>     int n = 0;
>     while (fread(rec, 1, sizeof rec, f) == sizeof rec) {      /* returns how many items it read */
>         printf("record %d: %u %u 0x%02X\n", n++, (unsigned)rec[0], (unsigned)rec[1], (unsigned)rec[2]);
>     }
>     fclose(f);
>     remove(path);                                   /* delete the demo file */
>     return 0;
> }
> ```
>
> ```text
> record 0: 0 0 0xFF
> record 1: 1 10 0xFF
> record 2: 2 20 0xFF
> ```
>
> - `fwrite(buffer, item_size, item_count, file)` and `fread(...)` return the number of **items** transferred. Comparing that with what you asked for is how you detect a short write (disk full) or the end of the file. `recreader_next` relies on this to notice a recording that was cut off.
> - **Always `fclose`** every file you `fopen`, or data may stay in memory and never reach the disk.
> - The `b` in `"wb"` means *binary*. On Windows a text-mode file converts `\n` to two bytes on the way out; binary mode never touches the bytes, which is why the project always uses it for recordings.


```c
typedef struct Recorder Recorder;
typedef struct RecReader RecReader;
```

In `recording.h` these are **opaque types**: the header only says that such structs exist. The fields are defined inside `recording.c`, so no other file can touch them. All other code uses functions (`recorder_write`, `recreader_next`). This is the C way of keeping a module's internals private.

```c
static void put_f64(uint8_t *out, double v) {
    uint64_t bits;
    memcpy(&bits, &v, 8);
    for (int i = 0; i < 8; i++) out[i] = (uint8_t)(bits >> (8 * i));
}
```

The arrival time is a `double`. To write it in a fixed byte order regardless of the CPU, copy its 64 bits into an integer (`memcpy`, as with `rd_f32`) and emit one byte at a time, lowest first. `bits >> (8 * i)` shifts the wanted byte down to the bottom, and the `(uint8_t)` cast keeps just those 8 bits. `get_f64` does the reverse.

`recorder_write` builds an 11-byte header the same way and calls `fwrite` for the header and then for the payload. Files are opened with mode `"wb"` / `"rb"`: the `b` (binary) matters on Windows, where text mode would silently translate some bytes.

`recreader_next` returns `1` and fills in its output arguments, or `0` at the end of the file. It also returns `0` if a record's declared length is larger than `REC_MAX_PAYLOAD` (a corrupt file) or if the file ends in the middle of a record (for example, you pulled the plug), so a damaged recording never crashes the program: it just stops early.

Why bother? Because replay feeds the *identical bytes at identical arrival times* through the same code. A bug you see once can be reproduced forever, and you can tune parameters without walking the scan again. Professional robotics teams call these "bag files".
