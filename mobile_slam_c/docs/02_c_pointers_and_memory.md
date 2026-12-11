# 02: C from zero, part 2: pointers, structs, memory, files, bits

Chapter 01 covered the language you could also find in most other languages. This chapter covers what makes C *C*: you work directly with **memory**. Everything the scanner does with packets, point clouds and threads rests on the ideas here, so take it slowly and run the examples.

---

## 1. Memory is a long row of numbered boxes

Your program's data lives in the computer's memory, which you can picture as a very long row of **bytes**, each with a number called its **address**. When you write `int x = 42;` the compiler reserves 4 consecutive bytes for `x` and stores the number in them.

```
[figure: memory and pointers]
```

A **pointer** is a variable whose value is *an address*. It "points at" a place in memory. Two operators go with it:

| Syntax | Meaning |
|---|---|
| `&x` | "the address of `x`" |
| `*p` | "the thing `p` points at" (called **dereferencing**) |
| `int *p` | declares `p` as "a pointer to an `int`" |

```c
/* ex10_pointers.c */
#include <stdio.h>

int main(void)
{
    int x = 42;
    int *p = &x;              /* p holds the address of x */

    printf("x = %d, *p = %d\n", x, *p);
    *p = 99;                  /* write THROUGH the pointer: changes x */
    printf("after *p = 99, x = %d\n", x);
    printf("p points at x? %s\n", p == &x ? "yes" : "no");
    return 0;
}
```

```text
x = 42, *p = 42
after *p = 99, x = 99
p points at x? yes
```

The type matters: an `int *` knows that what it points at is 4 bytes to be read as an integer; a `double *` knows to read 8 bytes as a floating-point number. The address itself is just a number.

### Why pointers exist: letting a function change your variable

Chapter 01 said function arguments are **copies**. A pointer lets a function reach back to the caller's variable:

```c
/* ex11_swap.c */
#include <stdio.h>

static void swap_copy(int a, int b) { int t = a; a = b; b = t; }      /* swaps copies only */
static void swap_ptr(int *a, int *b) { int t = *a; *a = *b; *b = t; } /* swaps the originals */

int main(void)
{
    int x = 1, y = 2;
    swap_copy(x, y);
    printf("after swap_copy: x=%d y=%d\n", x, y);
    swap_ptr(&x, &y);
    printf("after swap_ptr:  x=%d y=%d\n", x, y);
    return 0;
}
```

```text
after swap_copy: x=1 y=2
after swap_ptr:  x=2 y=1
```

This is how C functions give back **more than one result**, called *output parameters*. You saw it at the end of chapter 01 (`stats(..., &mean, &max)`) and it is how the decoder works:

```c
int decode_lidar_packet(const uint8_t *data, size_t len, double dist_unit, LidarPacket *out);
```

The caller creates a `LidarPacket` and passes its address; the function fills it in and returns `1` or `0` for success. That pattern (**"return a status, write the data through a pointer"**) is the C substitute for exceptions and multiple return values, and it appears in nearly every module of this project.

A second reason: **size**. A `LidarPacket` is about 15,000 bytes. Passing it by value would copy 15 KB on every call; passing a pointer copies 8 bytes.

### `const`: promising not to modify

```csnip
int decode_lidar_packet(const uint8_t *data, ...);   /* data: read-only        */
void lidar_to_base(const Vec3 *pts, const double *motor_rad, size_t n, double zadjust_rad, Vec3 *out);
/* pts and motor_rad are read-only inputs; out is written */
```

`const uint8_t *data` means "a pointer to bytes that **I will not modify through this pointer**". The compiler enforces it. It documents the contract: when you see `const` the function only reads; when you do not, it may write. Reading a function's parameter list tells you which are inputs and which are outputs.

### NULL, and what can go wrong

A pointer that points at nothing holds the special value **`NULL`**. Using a `NULL` pointer (`*p` when `p` is `NULL`) crashes the program. Functions that can fail to produce an object return `NULL` to say so, and callers must check:

```csnip
Recorder *rec = recorder_open(path);
if (!rec) { fprintf(stderr, "cannot create %s\n", path); return 1; }
```

Three classic pointer bugs, all of which the sanitizers in doc 07 are designed to catch:

| Bug | What happened |
|---|---|
| **Uninitialised pointer** | `int *p;` then `*p = 5;`. `p` held garbage, so you wrote to a random address |
| **Dangling pointer** | pointing at memory that is gone (a local variable of a function that has returned, or a block that was `free`d) |
| **Out of bounds** | reading or writing beyond the end of an array through a pointer |

C will not stop you. Defensive habits (initialise everything, check for `NULL`, keep indexes in range) are not optional.

---

## 2. Arrays and pointers are close relatives

```c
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
```

```text
p[0]=0x28  p[1]=0x23
*(p+2)=0xFF  (the same as p[2])
block[0]=0xFF block[1]=0xEE
block is 2 elements after data
```

- **In nearly every expression, the name of an array turns into a pointer to its first element.** So `p = data;` works without `&`.
- `p[i]` is defined as `*(p + i)`. **Adding to a pointer moves it by whole elements, not bytes**: for a `uint8_t *`, `p + 2` is 2 bytes on; for a `double *` it would be 16 bytes on. The compiler multiplies by the element size for you.
- This is exactly how `decode_lidar_packet` walks a packet: `const uint8_t *blk = data + b * BLOCK_LEN;` points at the start of block number `b`, and `blk[2]` is that block's azimuth byte. Anything that is "a pointer plus an offset" is a **view into the same memory**, with no copying.
- **Arrays lose their size when passed to a function.** A function parameter written `const double *values` receives only the address. That is why nearly every function in the project takes the array **and a separate count**: `(const Vec3 *pts, size_t n)`. `sizeof` inside the function would give the size of the *pointer* (8), not of the array.

---

## 3. `struct`: bundling values together

A **struct** groups several variables (**fields**, or *members*) under one name, like a record.

```c
/* ex13_struct.c */
#include <stdio.h>
#include <math.h>

typedef struct { double x, y, z; } Vec3;

static Vec3 v3_add(Vec3 a, Vec3 b)            /* structs can be passed and returned by value */
{
    Vec3 r = {a.x + b.x, a.y + b.y, a.z + b.z};
    return r;
}

static double v3_norm(const Vec3 *v)          /* or passed by pointer: no copy */
{
    return sqrt(v->x * v->x + v->y * v->y + v->z * v->z);
}

static void v3_scale_in_place(Vec3 *v, double k)
{
    v->x *= k;  v->y *= k;  v->z *= k;        /* modifies the caller's struct */
}

int main(void)
{
    Vec3 a = {1.0, 2.0, 2.0};                 /* initialise by position */
    Vec3 b = {.z = 4.0};                      /* initialise by name; the rest become 0 */
    Vec3 c = v3_add(a, b);

    printf("c = (%g, %g, %g)\n", c.x, c.y, c.z);
    printf("|a| = %g\n", v3_norm(&a));
    v3_scale_in_place(&a, 2.0);
    printf("a after scaling = (%g, %g, %g)\n", a.x, a.y, a.z);
    return 0;
}
```

```text
c = (1, 2, 6)
|a| = 3
a after scaling = (2, 4, 4)
```

- `typedef struct { ... } Vec3;` defines the struct **and gives it the name `Vec3`** so you do not have to write `struct` every time.
- **`.`** reads a field from a struct *variable* (`c.x`). **`->`** reads a field through a *pointer* to a struct (`v->x` is shorthand for `(*v).x`). Use whichever matches what you have.
- Structs are copied by assignment: `Vec3 d = a;` makes a separate copy. The scan-matching code relies on this: when the mapper writes `IcpParams prm = cfg->icp;` it takes a *copy*, so changing `prm.sigma_t` leaves the configuration alone.
- Small structs (a `Vec3` is 24 bytes) are passed by value; large ones (a `LidarPacket`, a `Mapper`) by pointer.
- **Designated initialisers** `{.z = 4.0}` set named fields; everything not named is zero. `Vec3 b = {0};` is the usual way to start from all zeros.
- A struct can contain arrays, other structs, and pointers. The `Pipeline` struct in doc 07 contains an `ImuOrientation`, two `ClockSync`s and a 15 KB scratch packet, all stored *inside* it.

Memory layout: a `Vec3` is just three `double`s one after another, 24 bytes. The compiler may insert unused padding bytes between fields of mixed sizes so that each field sits at an address its type prefers (**alignment**). This is why you never read a network packet by casting its bytes to a struct: padding and byte order would not match (doc 03).

---

## 4. Where memory comes from: the stack and the heap

Every program has two main places to keep data.

```
[figure: stack and heap]
```

**The stack.** Local variables (including local arrays and structs) live on the stack. When a function is called its locals are created automatically, and when it returns they vanish. Fast and automatic, but **small** (typically 1 to 8 MB) and **temporary**. Putting a 15 KB packet on the stack is fine once; putting a 12 MB array there overflows the stack and crashes. That is why the project keeps big scratch buffers inside the `Pipeline` struct, which is allocated on the heap.

**The heap.** Memory you request explicitly with `malloc`, which stays until you give it back with `free`. It can be as large as the machine allows and lives as long as you want, but **you** must manage it.

| Function | What it does |
|---|---|
| `malloc(n)` | reserve `n` bytes (contents are garbage); returns a pointer, or `NULL` if there is no memory |
| `calloc(count, size)` | reserve `count*size` bytes **zero-filled** |
| `realloc(p, n)` | resize a block to `n` bytes, possibly moving it; returns the (new) pointer |
| `free(p)` | give the block back. `free(NULL)` is harmless |

```c
/* ex14_growable.c */
#include <stdio.h>
#include <stdlib.h>

typedef struct { double *v; size_t n, cap; } DoubleList;   /* a growable array */

static void list_push(DoubleList *l, double x)
{
    if (l->n == l->cap) {                                  /* full: double the capacity */
        l->cap = l->cap ? l->cap * 2 : 4;
        double *bigger = (double *)realloc(l->v, l->cap * sizeof(double));
        if (!bigger) { fprintf(stderr, "out of memory\n"); exit(1); }
        l->v = bigger;
    }
    l->v[l->n++] = x;                                      /* store, then n = n + 1 */
}

int main(void)
{
    DoubleList list = {0};                                 /* v = NULL, n = 0, cap = 0 */
    for (int i = 0; i < 10; i++) {
        list_push(&list, i * 1.5);
        printf("pushed %4.1f: n=%zu cap=%zu\n", i * 1.5, list.n, list.cap);
    }
    double total = 0;
    for (size_t i = 0; i < list.n; i++) total += list.v[i];
    printf("total = %g\n", total);

    free(list.v);                                          /* every malloc/realloc needs ONE free */
    list.v = NULL;
    return 0;
}
```

```text
pushed  0.0: n=1 cap=4
pushed  1.5: n=2 cap=4
pushed  3.0: n=3 cap=4
pushed  4.5: n=4 cap=4
pushed  6.0: n=5 cap=8
pushed  7.5: n=6 cap=8
pushed  9.0: n=7 cap=8
pushed 10.5: n=8 cap=8
pushed 12.0: n=9 cap=16
pushed 13.5: n=10 cap=16
total = 67.5
```

This is a miniature of the project's `PointCloud` (doc 04). Walk through it:

- `DoubleList` has three fields: the pointer `v` to the heap block, `n` how many are stored, and `cap` how many *fit*. A growable array is always these three.
- When it is full, `realloc` to double the size. Doubling means that adding N items costs only about 2N copies in total.
- `(double *)realloc(...)`: `malloc` and friends return a generic `void *` ("a pointer to something"); the cast gives it the right type. (In C the cast is optional, but this project writes it.)
- `l->v[l->n++] = x;` is "store at index `n`, then add one to `n`".
- `realloc` is assigned to a *separate* variable first so that if it fails and returns `NULL` we still hold the old block.

### The rules of heap memory

1. **Every `malloc`/`calloc` needs exactly one `free`.** Forget it and you have a **memory leak**; over hours of scanning, a leak of one scan's worth of points per scan would fill the Pi's RAM.
2. **Do not use memory after freeing it** (*use-after-free*): the block now belongs to someone else.
3. **Do not free twice** (*double free*): this corrupts the allocator and usually crashes.
4. **Always check the result of `malloc`.** This project wraps it so you cannot forget: `xmalloc` prints a message and aborts if it returns `NULL` (doc 04).
5. **Ownership.** At any moment each heap block has exactly one **owner**: the code responsible for freeing it. Ownership can be *handed over* (the scan assembler gives its buffers to a `Scan`, then sets its own pointers to `NULL` so it cannot free or reuse them; doc 06). Write ownership down in comments. Every header in this project says who owns what.

Setting a pointer to `NULL` after freeing it (as in the example) is a cheap safety net: a later accidental `free` of it does nothing instead of crashing.

---

## 5. Several files: headers, `static`, and the linker

Real programs are split across files. The compiler translates each `.c` file separately, so each file needs to *know about* the functions and types the other files provide. That is what **header files** are for.

- A **declaration** says "this exists": a function prototype, or a `struct` layout. It can appear many times.
- A **definition** is the real thing: the function body. It must appear exactly once in the whole program.
- A **header** (`.h`) holds declarations; a **source file** (`.c`) holds definitions. A file that wants to use a module does `#include "module.h"`.

Here is a complete two-module program. First the header:

```c
/* ex15_modules/geometry.h */
#ifndef GEOMETRY_H
#define GEOMETRY_H

typedef struct { double x, y; } Point;

double point_distance(Point a, Point b);   /* declaration: what the module offers */
int point_count(void);                     /* how many distances were computed   */

#endif
```

The implementation:

```c
/* ex15_modules/geometry.c */
#include "geometry.h"
#include <math.h>

static int g_calls = 0;                    /* private to this file */

double point_distance(Point a, Point b)
{
    g_calls++;
    return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
}

int point_count(void) { return g_calls; }
```

And a user of the module:

```c
/* ex15_modules/main.c */
#include <stdio.h>
#include "geometry.h"

int main(void)
{
    Point a = {0, 0}, b = {3, 4};
    printf("distance = %g\n", point_distance(a, b));
    printf("distance = %g\n", point_distance(b, a));
    printf("calls so far: %d\n", point_count());
    return 0;
}
```

Compile the two `.c` files and link them together:

```
gcc -Wall -Wextra ex15_modules/main.c ex15_modules/geometry.c -o ex15 -lm
./ex15
```

```text
distance = 5
distance = 5
calls so far: 2
```

What to notice:

- **Include guard.** `#ifndef GEOMETRY_H ... #define GEOMETRY_H ... #endif` makes the header safe to include twice in one file (which happens when A includes B and C, and both include D). The first time, the name is not defined, so the contents are processed and the name gets defined; the second time the whole thing is skipped. Every header in `src/` has one.
- **`"geometry.h"` with quotes** searches your own directory first; `<stdio.h>` with angle brackets searches the system directories.
- **`static` on a variable or function at file level means "visible only in this file".** `g_calls` cannot be touched from `main.c`, even by mistake. Without `static` a name is **external**: visible to the linker across all files, so two files defining the same name collide. Rule used throughout the project: *everything is `static` unless another file needs it.*
- The header is the **public interface**; the `.c` file is the hidden implementation.

### Opaque types: hiding the fields

A header can declare that a struct exists without saying what is in it:

```csnip
typedef struct Recorder Recorder;      /* in recording.h: "a Recorder exists" */
Recorder *recorder_open(const char *path);
```

Other files can hold a `Recorder *` and pass it around, but cannot look inside, because the fields are defined only in `recording.c`. This is how C does *encapsulation*: callers can only use the functions you provide.

### Function pointers

Just as a variable has an address, so does a function. A **function pointer** lets you pass "a function to call" as a value:

```c
/* ex16_callback.c */
#include <stdio.h>

typedef void (*LogFn)(const char *msg);       /* "pointer to a function taking a string, returning nothing" */

static void log_to_screen(const char *msg) { printf("[log] %s\n", msg); }

static void do_work(LogFn log)
{
    if (log) log("starting");                 /* NULL means "stay quiet" */
    if (log) log("done");
}

int main(void)
{
    do_work(log_to_screen);                   /* the name of a function is its address */
    do_work(NULL);
    return 0;
}
```

```text
[log] starting
[log] done
```

`Pipeline` stores a `LogFn`, the tests pass `NULL` to stay quiet, and `mobile_scan` passes a function that prints. Thread entry points (doc 07) are function pointers too.

---

## 6. The preprocessor

Before compilation, the preprocessor handles every line starting with `#` by plain text manipulation.

| Directive | Purpose |
|---|---|
| `#include <x.h>` / `"x.h"` | paste in a file |
| `#define NAME text` | replace `NAME` with `text` from here on |
| `#define F(a) ...` | a **macro** with parameters |
| `#ifdef NAME` / `#ifndef` / `#else` / `#endif` | include code only if a name is (not) defined |

```c
/* ex17_preprocessor.c */
#include <stdio.h>

#define N_BLOCKS 12
#define BLOCK_LEN 103
#define FOOTER_OFFSET (N_BLOCKS * BLOCK_LEN)    /* parenthesise! */
#define SQUARE(x) ((x) * (x))                   /* parenthesise the parameters too */

#ifdef _WIN32
#define PLATFORM "Windows"
#else
#define PLATFORM "Linux or similar"
#endif

int main(void)
{
    printf("footer offset = %d\n", FOOTER_OFFSET);
    printf("SQUARE(2 + 3) = %d\n", SQUARE(2 + 3));
    printf("built for: %s\n", PLATFORM);
    return 0;
}
```

On Windows this prints (on a Pi the last line says `Linux or similar`):

```text
footer offset = 1236
SQUARE(2 + 3) = 25
built for: Windows
```

- A macro is **text replacement**, not a function call. Without the parentheses `SQUARE(2 + 3)` would become `2 + 3 * 2 + 3 = 11`. That is why the macros in the project wrap everything in parentheses.
- `#ifdef _WIN32` is how `platform.c` holds **two implementations in one file**: the compiler on Windows defines `_WIN32`, so it sees the Windows half; on the Pi it sees the POSIX half. The other half is not compiled at all. This is how one program can run on two operating systems.
- Prefer `static inline` functions or `const` variables to macros where you can: they are type-checked. Macros are for constants, include guards and platform switches.

---

## 7. Bits, bytes, and binary data

Firmware lives here. A byte is 8 **bits**; one byte is written as two **hexadecimal** digits (`0xFF` = 255 = `11111111`). The bitwise operators work on the individual bits:

| Operator | Meaning | Example |
|---|---|---|
| `a & b` | AND: bit is 1 if both are 1. Used to **keep** some bits (a *mask*) | `0x2328 & 0x00FF` = `0x28` |
| `a | b` | OR: bit is 1 if either is. Used to **combine** values | `0x2300 | 0x28` = `0x2328` |
| `a ^ b` | XOR: bit is 1 if they differ | |
| `~a` | NOT: flip every bit | |
| `a << n` | shift left by `n` bits = multiply by 2ⁿ | `1 << 8` = 256 |
| `a >> n` | shift right = divide by 2ⁿ (for unsigned) | `0x2328 >> 8` = `0x23` |

### Little-endian numbers

A 16-bit number needs 2 bytes, and there are two ways to order them. **Little-endian** puts the *least significant byte first*, and it is what your Pi's CPU, the LiDAR and the IMU all use.

```
[figure: little-endian]
```

```c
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
```

```text
u16 = 9000
u32 = 1000000
24-bit raw as unsigned = 0xFFE000 = 16769024
sign-extended = -8192  ->  -0.5000 rad in Q14
```

- To assemble a 16-bit number: take the second byte, shift it left 8 (so it moves into the upper half), and OR in the first byte. `0x23 << 8 = 0x2300`, `| 0x28 = 0x2328`.
- **Cast before you shift** (`(uint32_t)p[3] << 24`). A `uint8_t` is promoted to a *signed* `int` for arithmetic; shifting a value into the top bit of a signed `int` is undefined behaviour. The cast makes it an unsigned 32-bit value first.
- **Sign extension.** A 24-bit signed number uses bit 23 as its sign. Loaded into a 32-bit `int`, bit 23 is just another bit, so a negative value looks like a big positive one (`0xFFE000` = 16,769,024). If bit 23 is set (`raw & 0x800000`), subtract 2²⁴ (`0x1000000`) to get the correct negative value, `-8192`.
- **Q14 fixed point.** The integer `-8192` *means* `-8192 / 16384 = -0.5` radians. Storing a fraction as an integer scaled by a power of two is how microcontrollers avoid floating-point.
- Why never cast a byte buffer straight to a `struct` or a `uint32_t *`? The CPU may require the address to be a multiple of 4 (an *unaligned* read can crash on some ARM chips), the compiler may insert padding, and the byte order may differ. Assembling numbers byte by byte is correct everywhere.

### Reinterpreting bits: `memcpy`

To turn 4 bytes into a `float` you must not cast the pointer (the language forbids reading an object through the wrong type, "strict aliasing", and the compiler may produce wrong code). Copy the bits with `memcpy` instead:

```csnip
uint32_t bits = rd_u32(p);
float f;
memcpy(&f, &bits, sizeof f);     /* the 32 bits are copied, not converted */
```

The compiler turns this into a single instruction. That is `rd_f32` in `packets.c`.

---

## 8. Undefined behaviour, warnings, and how C bugs hide

"Undefined behaviour" (UB) means the language places **no requirements** on what happens. The program might crash, give a wrong answer, appear to work, or work today and fail after you change an unrelated line or the compiler version. The things in this chapter that are UB:

- reading or writing outside an array or allocated block;
- using a pointer after `free`, or an uninitialised pointer;
- signed integer overflow;
- shifting by too many bits or into the sign bit;
- reading a variable that was never assigned;
- two threads writing the same variable without synchronisation (a *data race*, doc 07).

Your defences, all used in this project:

1. **Compiler warnings** (`-Wall -Wextra -Werror`): the first line of defence, free, and catching most mistakes.
2. **Sanitizers.** Compiling with `-fsanitize=address,undefined` makes the program check every memory access and every arithmetic operation while it runs, and report the exact line when something is illegal. The whole test suite was run this way (doc 07).
3. **Tests** that prove behaviour (`tests/test_main.c`).
4. **Habits**: initialise variables, check every `malloc`, pair every `malloc` with a `free`, keep the array and its length together, prefer `static const` and `static inline` over macros, and keep functions short.

---

## 9. Reading compiler errors

Compiler messages look hostile; they are not. A few you will meet:

| Message | Usually means |
|---|---|
| `error: 'foo' undeclared` | you used a name the compiler has not seen: a missing `#include`, a typo, or a use before its prototype |
| `warning: implicit declaration of function` | you called a function with no prototype (missing header) |
| `error: expected ';' before ...` | a semicolon is missing on the **previous** line |
| `warning: format '%d' expects 'int' but argument has type 'double'` | wrong `printf` placeholder |
| `warning: unused variable 'x'` | declared but never used; remove it |
| `undefined reference to 'foo'` | the **linker** could not find a definition: you forgot to compile or link a `.c` file, or `-lm` |
| `Segmentation fault` (at run time) | you dereferenced a bad pointer (NULL, dangling, or out of range) |

Always fix the *first* error first: later ones are often side effects of it.

---

## Answers to the "Check yourself" questions

**Chapter 01**

1. `printf("%d\n", 9 / 4);` prints `2` (integer division). `9 / 4.0` is `2.25`, but must be printed with `%f` (or `%g`); printing a `double` with `%d` is a bug.
2. `x + 100` is computed as the `int` 300, then converted back into the 8-bit `x`: 300 mod 256 = **44**. Unsigned wrap-around is well defined.
3. The array has valid indexes 0 to 3. With `i <= 4` the last pass reads `a[4]`, one element past the end: undefined behaviour (it may even appear to work).
4. `==` compares the *addresses* of the two strings, not their contents. Use `strcmp(name, "LASF") == 0`.
5. Keep a `smallest` variable. Start it at a large value (or at the first valid reading) and update it with `if (values[i] < smallest) smallest = values[i];` inside the loop, then return it through another pointer parameter.

**This chapter's exercises**

1. *What is the output?* `int a[3] = {10, 20, 30}; int *p = a + 1; printf("%d %d\n", *p, p[1]);` Answer: `20 30`.
2. *What is wrong with this?* `int *p = malloc(4 * sizeof(int)); p[4] = 1; free(p);` Answer: the valid indexes are 0 to 3, so `p[4]` writes past the end of the block (undefined behaviour).
3. *Why is this a bug?* `int *make(void) { int x = 5; return &x; }` Answer: `x` is a local variable and disappears when `make` returns, so the returned pointer dangles.
4. *Write a macro or function* that extracts bit `n` of a byte `b`. Answer: `(b >> n) & 1`.
5. *Which of these decodes `{0x01, 0x02}` as a 16-bit little-endian number, and what value does it give?* `p[0] | (p[1] << 8)` gives `0x0201` = 513; `p[1] | (p[0] << 8)` is the big-endian reading, `0x0102` = 258.

---

## What to carry into the project

| C idea | Where it matters in the scanner |
|---|---|
| pointers and `const` | every function that takes an array or a struct |
| array + separate count | `(const Vec3 *pts, size_t n)` everywhere |
| output parameters, return a status | `decode_lidar_packet`, `kd_nearest`, `lin_solve` |
| `struct` and `->` | `Mapper`, `Pipeline`, `ImuOrientation`, ... |
| `malloc`/`free` and ownership | `PointCloud`, `Scan`, `Target`, the hash table |
| headers, `static`, opaque types | every module |
| function pointers | the log callback, thread entry points |
| `#ifdef` | the Windows and POSIX halves of `platform.c` |
| bit operations and little-endian | `packets.c`, `recording.c`, `output.c` |
| undefined behaviour and sanitizers | the checks listed in doc 07 |

Chapter 08 is a one-page cheat sheet of everything in these two chapters. Next, doc 03 opens the first real source file, `packets.c`, and by now you can read every line of it.
