# 08: C cheat sheet and index

A reference to keep beside you. Everything here is taught in docs 01 and 02, and used in the project; the last table says where.

---

## Types

| Type | Size | Notes |
|---|---|---|
| `char` | 1 byte | a character, or a small integer |
| `int` | usually 4 bytes | "at least 16 bits" is all the standard promises |
| `uint8_t` `uint16_t` `uint32_t` `uint64_t` | exactly 1, 2, 4, 8 bytes | unsigned; from `<stdint.h>`; wraps on overflow |
| `int8_t` `int16_t` `int32_t` `int64_t` | exactly 1, 2, 4, 8 bytes | signed; overflow is **undefined** |
| `size_t` | pointer-sized, unsigned | for sizes, counts and array indexes; `%zu` |
| `float` / `double` | 4 / 8 bytes | about 7 / 15 digits |
| `T *` | pointer-sized | the address of a `T` |

Literals: `12` int, `12U` unsigned, `12LL` long long, `1.5` double, `1.5f` float, `1e-6` double, `0x2A` hex, `'A'` char, `"text"` string (ends with a hidden `'\0'`).

## Operators

| | |
|---|---|
| arithmetic | `+ - * / %` (`/` on two integers truncates; `%` is integers only) |
| compare | `== != < > <= >=` (give 1 or 0) |
| logic | `&& || !` (short-circuit; 0 is false, anything else true) |
| assign | `= += -= *= /= |= &= <<= >>=` |
| step | `x++` (old value) `++x` (new value) `x--` `--x` |
| pick | `cond ? a : b` |
| bits | `& | ^ ~ << >>` |
| size and cast | `sizeof x`, `(double)x` |
| pointers | `&x` address of, `*p` value at, `p->f` field of `*p`, `p[i]` is `*(p + i)` |

## Control flow

```csnip
if (a) { ... } else if (b) { ... } else { ... }
for (int i = 0; i < n; i++) { ... }      /* i = 0 .. n-1 */
while (cond) { ... }
do { ... } while (cond);
break;      /* leave the innermost loop or switch */
continue;   /* next pass of the innermost loop   */
switch (x) { case 1: ...; break; default: ...; }
return value;
```

## Functions and files

```csnip
double clamp(double v, double lo, double hi);   /* prototype (usually in a .h file) */

static double clamp(double v, double lo, double hi)   /* definition; static = private to this file */
{
    return v < lo ? lo : (v > hi ? hi : v);
}
```

- Arguments are **copies**. To let a function change a variable, pass `&variable` and use `*p` inside.
- Header (`.h`): include guard + declarations. Source (`.c`): definitions. `#include "mine.h"` / `#include <system.h>`.
- Compile each `.c` to an object file, then **link** them: `gcc a.c b.c -o prog -lm`.

## Arrays, strings, structs

```csnip
double a[4] = {0};                   /* 4 doubles, all zero; indexes 0..3; NO bounds checking */
a[3 * r + c]                         /* a flat array used as a row-major matrix */

char s[] = "LASF";                   /* 5 bytes including '\0' */
strlen(s)  strcmp(s, "x") == 0  snprintf(buf, sizeof buf, "%d", n)

typedef struct { double x, y, z; } Vec3;
Vec3 v = {1, 2, 3};   v.x   (&v)->x   Vec3 w = {.z = 4};
```

## Memory

```csnip
T *p = (T *)malloc(n * sizeof *p);   /* heap: n elements of T; garbage contents */
T *q = (T *)calloc(n, sizeof *q);    /* heap, zero-filled                       */
p = (T *)realloc(p, 2 * n * sizeof *p);   /* resize (may move; check the result) */
free(p);  p = NULL;                  /* exactly one free per allocation         */
memcpy(dst, src, bytes);             /* copy; regions must NOT overlap          */
memmove(dst, src, bytes);            /* copy; overlap allowed                   */
memset(p, 0, bytes);                 /* fill with a byte value                  */
```

Stack = local variables (automatic, small). Heap = `malloc` (you manage it).

## printf placeholders

`%d` int, `%u` unsigned, `%zu` size_t, `%lld` long long, `%f` `%.3f` `%g` double, `%c` char, `%s` string, `%x` hex, `%p` pointer, `%%` a percent sign. The placeholder **must match** the argument's type.

## Preprocessor

```csnip
#define N 12                       /* constant: text replacement */
#define SQ(x) ((x) * (x))          /* macro: parenthesise everything */
#ifndef GUARD_H / #define GUARD_H / ... / #endif    /* include guard */
#ifdef _WIN32 ... #else ... #endif                  /* platform switch */
```

## Bits and bytes

```csnip
v & 0xFF            /* keep the low byte                        */
(v >> 8) & 0xFF     /* the second byte                          */
(uint32_t)p[1] << 8 /* cast BEFORE shifting                     */
p[0] | (p[1] << 8)  /* little-endian 16-bit read                */
x & (1u << n)       /* is bit n set?                            */
if (raw & 0x800000) raw -= 0x1000000;   /* sign-extend a 24-bit value */
```

---

## The bugs C lets you write, and what they look like

| Bug | Typical symptom | Prevention |
|---|---|---|
| `=` instead of `==` | condition always true | `-Wall` warns |
| integer division `1 / 2` | result is 0 | write `1.0 / 2` |
| array index out of range | crash later, or wrong values elsewhere | check indexes; run with `-fsanitize=address` |
| uninitialised variable | different results each run | initialise at declaration |
| forgot to `free` | memory use grows over time (leak) | one owner per block; pair every allocation |
| use after `free` / dangling pointer | crash, or silently corrupted data | set pointers to `NULL` after `free`; do not return `&local` |
| `free` twice | crash inside `free` | `NULL` after `free` |
| unsigned subtraction goes "negative" | huge number, endless loop | think before subtracting `size_t`s |
| signed overflow, bad shift | works in testing, breaks with another compiler | use unsigned for bit patterns; `-fsanitize=undefined` |
| `printf` placeholder mismatch | garbage output | `-Wall` warns |
| string compared with `==` | always "different" | `strcmp(a, b) == 0` |
| two threads write one variable | rare, random wrong results | mutex or `atomic` |
| macro without parentheses | wrong arithmetic | parenthesise the macro and its arguments |

Sanitizers in one line: `gcc -g -fsanitize=address,undefined prog.c -o prog && ./prog` makes the program report the exact line of an illegal memory access or arithmetic operation.

---

## Where each idea appears in the project

| Idea | Taught in | Example in the code |
|---|---|---|
| `printf`, types, loops, functions | 01 | everywhere; start with `mobile_scan.c` |
| integer division and `%` | 01 section 3 | `seq = c / 16, laser = c % 16` in `packets.c` |
| arrays, flat 2-D indexing | 01 section 7 | `Mat3.m[3*r + c]`, `A[6*a + k]` in `icp.c` |
| strings, `strcmp`, `snprintf` | 01 section 7; 07 | command-line parsing, `pipeline_status_line` |
| pointers, `const`, out-parameters | 02 section 1 | `decode_lidar_packet(..., LidarPacket *out)` |
| pointer arithmetic | 02 section 2; 03 | `data + b * BLOCK_LEN` |
| `struct`, `.` and `->` | 02 section 3; 03 | `Vec3`, `Pose`, `Pipeline` |
| structs holding arrays, returned by value | 04 | `Mat3` |
| `malloc`, `realloc`, `free` | 02 section 4; 04 | `pc_push`, `xmalloc` |
| ownership and hand-over | 02 section 4; 06 | `scan_assembler_add` |
| headers, include guards, `static` | 02 section 5 | every `.h` file |
| opaque types | 02 section 5 | `Recorder`, `RecReader` |
| function pointers, `void *` | 02 section 5; 07 | `LogFn`, `PlatThreadFn` |
| `#define`, `#ifdef` | 02 section 6; 03 | `packets.h`, `platform.c` |
| shifts, masks, little-endian | 02 section 7; 03 | `rd_u16`, `rd_u32`, `put_u32` |
| sign extension, Q14 fixed point | 02 section 7; 03 | motor angle in `decode_lidar_packet` |
| `memcpy` to reinterpret bits | 02 section 7; 03 | `rd_f32` |
| file I/O (`fopen`, `fwrite`) | 03 | `recording.c`, `output.c` |
| bit packing | 04 | `cube_key` in `pointcloud.c` |
| hash tables, linear probing | 04 | `VoxelGrid` |
| recursion | 04 | `build_range`, `nn_search` in `kdtree.c` |
| unsigned traps, `memmove` | 05 | `push_history` in `imu.c` |
| binary search | 05 | `imu_rotation_at` |
| nested loops, `break`, `continue` | 06 | `icp_register` |
| ring buffers | 07 | `pending` in `Pipeline`, `RxQueue` |
| command line (`argc`, `argv`) | 07 | `parse_args` in `mobile_scan.c` |
| threads, mutexes, condition variables | 07 | `rxqueue.c`, `listener_main` |
| signals, `volatile` | 07 | the Ctrl+C handler |
| macros that look like functions | 07 | `CHECK`, `DEG2RAD` |
| undefined behaviour and sanitizers | 02 section 8; 07 | the test runs under UBSan and ASan |

---

## Where to go next

- **Read the code.** Open `src/packets.c` beside doc 03 and follow along, then `src/slam_math.h`. By then you can read all of it.
- **Change something.** Add a fifth field to an example, change the voxel size, print a decoded packet from a recording (exercise 1 at the end of doc 07).
- **Write something small.** A program that reads a recording with `recreader_next` and prints how many LiDAR and IMU datagrams it holds is a short program using `recording.h`, and exercises almost everything in docs 01 and 02.
- **Books.** *The C Programming Language* by Kernighan and Ritchie is short and is still the best introduction; *Modern C* by Jens Gustedt (free online) covers C11, the version this project uses.
