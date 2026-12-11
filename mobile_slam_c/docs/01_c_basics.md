# 01: C from zero, part 1: programs, types, decisions, functions

You do not need to know any C to read this. By the end of this chapter and the next you will be able to read every file in this project. Each idea is shown in a **small program you can type in and run**, with the output it produces. The programs are also saved in `docs/examples/`, so you can compile them without typing.

Everything here has two purposes: to teach C, and to point at the exact place in the scanner code where the idea is used.

---

## 1. What C is

C is a **compiled** language. You write text (the *source code*), a program called the **compiler** translates it into machine code for your CPU, and the result is an executable file. Python works differently: an interpreter reads your text every time you run it. The compiled approach is why C is fast and why it is the language of firmware: there is no interpreter, no garbage collector, and nothing happens that you did not write.

The price is that C trusts you completely. It does not check array limits, it does not clear memory for you, and it lets you do things that are wrong. When you do something wrong, the result is often not an error message but a program that misbehaves *later*. A large part of learning C is learning the handful of ways that happens, and this series points each one out where it matters.

### How source becomes a program

```
[figure: build pipeline]
```

Four steps happen when you run the compiler, usually without you noticing:

1. **Preprocess.** Lines starting with `#` (such as `#include`) are handled first, as plain text substitution.
2. **Compile.** Each `.c` file is translated on its own into an **object file** (`.o`, or `.obj` on Windows) holding machine code for that file's functions.
3. **Link.** The **linker** joins all the object files, plus library code such as `printf` and `sin`, into one executable. This is where "undefined reference to `foo`" errors come from: you used a function that no object file defined.
4. **Run.** The operating system loads the executable and starts at a function called `main`.

You will compile with `gcc` (the standard on the Raspberry Pi) or, on Windows, with any C compiler such as `zig cc`, `clang` or Visual Studio's `cl`. In this series the commands are written for `gcc`; `zig cc` takes the same arguments.

---

## 2. Your first program

```c
/* ex01_hello.c */
#include <stdio.h>

int main(void)
{
    printf("Hello, scanner!\n");
    return 0;
}
```

Compile and run it:

```
gcc ex01_hello.c -o ex01_hello
./ex01_hello
```

```text
Hello, scanner!
```

Line by line:

- `/* ... */` is a **comment**: the compiler ignores it. (`// ...` also works, to the end of the line.)
- `#include <stdio.h>` pastes in the contents of the header file `stdio.h`, which *declares* the standard input/output functions, including `printf`. Without it the compiler would not know `printf` exists. Angle brackets `<...>` mean "a header that comes with the compiler"; we will meet the quoted form `"..."` for your own headers in chapter 02.
- `int main(void)` defines a **function** called `main`. Every C program starts running at `main`. `int` means it hands back an integer to the operating system when it finishes, and `(void)` means it takes no inputs.
- `{ ... }` braces group the statements that make up the function body.
- `printf("Hello, scanner!\n");` calls the function `printf` to print text. `\n` is a single **newline** character. Every statement ends with a **semicolon**.
- `return 0;` finishes `main` and reports **0 = success** to the operating system. Any other number means failure; your shell can check it, which is how `make` knows a program failed. `mobile_scan.c` returns 1 when it cannot start the network or create a file, and 2 for a bad command-line option, for exactly this reason.

### Useful compiler flags

```
gcc -std=c11 -Wall -Wextra -O2 prog.c -o prog -lm
```

| Flag | Meaning |
|---|---|
| `-std=c11` | use the C11 version of the language (this project requires it) |
| `-Wall -Wextra` | turn on warnings for suspicious code. **Always use these**; most beginner bugs show up as warnings |
| `-Werror` | treat every warning as an error (the project's Makefile does this for its own code) |
| `-O2` | optimise: make the program faster |
| `-g` | include debug information for a debugger |
| `-lm` | link the maths library (needed for `sin`, `sqrt`, ... on Linux) |

---

## 3. Variables and types

A **variable** is a named place to keep a value. C requires you to say **what type** of value it holds, because the type decides how many bytes it occupies and how those bytes are interpreted.

```c
/* ex02_types.c */
#include <stdio.h>
#include <stdint.h>

int main(void)
{
    int count = 7;              /* a whole number                   */
    double distance = 2.5;      /* a floating-point number          */
    char letter = 'A';          /* one character (really a small integer) */
    uint8_t byte = 255;         /* exactly 8 bits, 0..255           */
    int32_t signed32 = -40000;  /* exactly 32 bits, signed          */

    printf("count=%d distance=%f letter=%c byte=%u signed32=%d\n",
           count, distance, letter, (unsigned)byte, (int)signed32);
    printf("letter as a number: %d\n", letter);
    printf("sizeof(int)=%zu sizeof(double)=%zu sizeof(uint8_t)=%zu\n",
           sizeof(int), sizeof(double), sizeof(uint8_t));
    return 0;
}
```

```text
count=7 distance=2.500000 letter=A byte=255 signed32=-40000
letter as a number: 65
sizeof(int)=4 sizeof(double)=8 sizeof(uint8_t)=1
```

Things to take from this:

- **`int`** is a whole number, usually 32 bits. **`double`** is a 64-bit floating-point number (about 15 significant digits). **`float`** is a 32-bit one (about 7 digits). This project uses `double` almost everywhere for maths and `float` only where the IMU's wire format says so.
- **`char`** holds one byte and is also how text is stored: `'A'` is just the number 65. Characters and small integers are the same thing in C.
- **`sizeof(x)`** gives the size in bytes of a type or variable. It is evaluated by the compiler, not at run time.
- **Fixed-width integer types** from `<stdint.h>`: `uint8_t`, `uint16_t`, `uint32_t`, `uint64_t` (unsigned: 0 and up) and `int8_t`, `int16_t`, `int32_t`, `int64_t` (signed). The number is the **exact bit count** on every machine. Plain `int` only promises "at least 16 bits". When you describe a network packet or a hardware register you must know exactly how many bytes a field has, so firmware code uses these types. `packets.c` and `recording.c` are full of them.
- **`size_t`** is the unsigned type the language uses for sizes and counts of things in memory (the result of `sizeof`, the number of elements in an array). You will see it for every array length in the project.
- **`printf`** prints with a **format string**: each `%` placeholder is replaced by the next argument. The common ones:

| Placeholder | Prints | Argument type |
|---|---|---|
| `%d` | signed integer | `int` |
| `%u` | unsigned integer | `unsigned int` |
| `%zu` | a size or count | `size_t` |
| `%lld` | big signed integer | `long long` (e.g. `int64_t`) |
| `%f`, `%.3f` | decimal number (3 = digits after the point) | `double` |
| `%g` | decimal number, compact | `double` |
| `%c` | one character | `char` |
| `%s` | text | `char *` (a string) |
| `%x` | hexadecimal | `unsigned int` |

The placeholder must match the argument's type. A mismatch (printing a `double` with `%d`) prints garbage and is a classic mistake. The `-Wall` flag catches it.

> **Why does `(unsigned)byte` appear?** In C, small integers are automatically promoted to `int` when used in an expression or passed to `printf`. The cast documents the intent and keeps the compiler quiet. Casts are covered below.

### Signed, unsigned, and overflow

An `uint8_t` can hold 0 to 255. What happens at 256?

```c
/* ex03_overflow.c */
#include <stdio.h>
#include <stdint.h>

int main(void)
{
    uint8_t u = 250;
    u = (uint8_t)(u + 10);        /* wraps around */
    printf("250 + 10 in a uint8_t = %u\n", (unsigned)u);

    int8_t s = -1;
    printf("int8_t -1 viewed as unsigned = %u\n", (unsigned)(uint8_t)s);
    return 0;
}
```

```text
250 + 10 in a uint8_t = 4
int8_t -1 viewed as unsigned = 255
```

**Unsigned** overflow is well defined: the value wraps around modulo 256 (for 8 bits), like a car's odometer. **Signed** overflow is *undefined behaviour* (UB): the language promises nothing, and a compiler may assume it never happens and generate code that does something surprising. Rule of thumb: use unsigned types for bit patterns, counters that may wrap, and anything read from bytes; use signed types for quantities that can be negative; never rely on signed overflow. The clock-sync code uses 64-bit integers (`int64_t`) for timestamps precisely so they cannot overflow in any realistic run.

The second line shows that the *same bits* can mean `-1` or `255`: the type decides the meaning. The 24-bit motor angle in `packets.c` is exactly this problem (doc 03).

### Integer division and casts

```c
/* ex04_division.c */
#include <stdio.h>

int main(void)
{
    int a = 7, b = 2;
    printf("7 / 2   = %d\n", a / b);              /* both integers: result is an integer */
    printf("7 %% 2   = %d\n", a % b);              /* remainder                            */
    printf("7.0 / 2 = %f\n", 7.0 / b);            /* one side is floating-point           */
    printf("(double)a / b = %f\n", (double)a / b);/* cast first, then divide              */
    printf("-7 / 2  = %d, -7 %% 2 = %d\n", -7 / 2, -7 % 2);
    return 0;
}
```

```text
7 / 2   = 3
7 % 2   = 1
7.0 / 2 = 3.500000
(double)a / b = 3.500000
-7 / 2  = -3, -7 % 2 = -1
```

- **Integer divided by integer gives an integer**, with the fraction thrown away (toward zero). This one is responsible for countless bugs: `1 / 2` is `0`, not `0.5`.
- `%` is the **remainder** operator. In C the result has the sign of the left operand: `-7 % 2` is `-1`. That is why `packets.c` has a helper called `pymod` for angles: for floating-point numbers the library function `fmod` behaves the same way, and angles need a result that is never negative.
- A **cast** `(double)a` converts a value to another type. Writing `(double)a / b` converts `a` first, so the division is done in floating-point.
- In `packets.c`: `int seq = c / 16, laser = c % 16;` uses integer division and remainder on purpose, to split a channel number 0..31 into "which half" and "which laser".

### Constants and `const`

```csnip
#define N_BLOCKS 12                          /* a macro: text replacement */
static const double G_MPS2 = 9.80665;        /* a typed constant          */
```

A `#define` is replaced by its text before compilation (more in chapter 02); the project's `GRAVITY` and `STREAM_LIDAR` are `#define`s. `const` makes a variable read-only: the compiler refuses code that tries to modify it. Both are used for constants; `const` has the advantage of a type and of obeying the scoping rules.

---

## 4. Operators and what counts as true

| Group | Operators | Notes |
|---|---|---|
| arithmetic | `+ - * / %` | see integer division above |
| comparison | `== != < > <= >=` | give `1` (true) or `0` (false) |
| logic | `&&` (and), `||` (or), `!` (not) | **short-circuit**: `a && b` does not evaluate `b` if `a` is false |
| assignment | `=` `+=` `-=` `*=` `/=` | `x += 5` means `x = x + 5` |
| increment | `x++`, `++x` | add 1; `n++` uses the old value, `++n` the new one |
| conditional | `cond ? a : b` | a one-line if/else that produces a value |
| bitwise | `& | ^ ~ << >>` | chapter 02 |

**There is no separate boolean in classic C: zero is false and anything else is true.** So `if (n)` means "if `n` is not zero" and `if (!ptr)` means "if the pointer is NULL". You will see this style everywhere in the project.

The most famous C bug: `=` assigns, `==` compares.

```csnip
if (x = 5)    /* BUG: assigns 5 to x, and the condition is always true */
if (x == 5)   /* correct */
```

`-Wall` warns about the first form.

Short-circuiting is used deliberately. In `mapper.c`:

```c
Quat R_imu_ref = use_imu ? imu_rotation_at(imu, t_ref) : quat_identity();
```

The conditional operator chooses between two values: if `use_imu` is true, ask the IMU, otherwise use the identity rotation. And in `packets.c`, `valid[b] = (blk[0] == 0xFF && blk[1] == 0xEE);` checks two bytes; the second is only examined if the first matched. The expression produces `1` or `0`, stored as the block's "valid" flag.

---

## 5. Making decisions and repeating

### `if` / `else`

```csnip
if (len != LIDAR_PACKET_LEN) return 0;           /* one-statement body needs no braces */

if (dt <= 0) {
    return;
} else if (dt > 0.2) {
    dt = 0.2;
} else {
    /* normal case */
}
```

If the body is a single statement the braces are optional; this project writes `if (...) return 0;` on one line for early exits ("guard clauses") and uses braces for anything longer.

### `for`, `while`, `do`...`while`

```c
/* ex05_loops.c */
#include <stdio.h>

int main(void)
{
    int sum = 0;
    for (int i = 0; i < 5; i++) {   /* init; condition; step */
        sum += i;
    }
    printf("sum of 0..4 = %d\n", sum);

    int n = 100, steps = 0;
    while (n > 1) {                 /* repeat while the condition holds */
        n /= 2;
        steps++;
    }
    printf("halvings from 100 to 1: %d\n", steps);

    for (int i = 0; i < 10; i++) {
        if (i % 2 == 0) continue;   /* skip to the next iteration */
        if (i > 7) break;           /* leave the loop entirely    */
        printf("%d ", i);
    }
    printf("\n");
    return 0;
}
```

```text
sum of 0..4 = 10
halvings from 100 to 1: 6
1 3 5 7 
```

- A `for` loop has three parts: `int i = 0` runs once at the start, `i < 5` is checked before every pass, `i++` runs after every pass. **Counting starts at 0**, so `i < 5` visits 0, 1, 2, 3, 4: five times. Every array loop in the project follows this pattern.
- `break` leaves the innermost loop; `continue` jumps to its next pass. `decode_lidar_packet` uses `continue` to skip invalid blocks and channels with no return, and `icp_register` uses `break` to stop an inner loop when there are too few matches.
- `do { ... } while (cond);` is like `while` but always runs at least once (the partitioning loop in `select_kth` in `kdtree.c` uses it).
- **A loop variable declared inside the `for` (`int i`) exists only inside that loop.**

### `switch`

A multi-way choice on an integer:

```csnip
switch (stream) {
case STREAM_LIDAR: on_lidar(...); break;
case STREAM_IMU:   on_imu(...);   break;
default:           break;
}
```

Each `case` must end with `break`, otherwise execution *falls through* into the next case (a surprising behaviour that is sometimes used on purpose, and often a bug).

### Enumerations

```csnip
enum { STREAM_LIDAR = 1, STREAM_IMU = 2 };
```

An `enum` gives names to a list of integer constants. (This project names its two datagram streams with `#define STREAM_LIDAR 0` and `#define STREAM_IMU 1` instead, which does the same job; you will meet both styles in other people's code.)

---

## 6. Functions

A function takes inputs (**parameters**), does something, and optionally returns a result.

```c
/* ex06_functions.c */
#include <stdio.h>

static double square(double x);          /* prototype: promises the function exists */

static int clamp_int(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void report(const char *label, double value)
{
    printf("%s = %.2f\n", label, value);   /* void: returns nothing */
}

int main(void)
{
    report("square(3)", square(3.0));
    printf("clamp_int(15, 0, 10) = %d\n", clamp_int(15, 0, 10));
    return 0;
}

static double square(double x)           /* the definition, after its first use */
{
    return x * x;
}
```

```text
square(3) = 9.00
clamp_int(15, 0, 10) = 10
```

- A function has a **return type**, a **name**, and **parameters** with types. `void` as the return type means "returns nothing".
- A **prototype** (the first line, ending with `;`) *declares* a function so it can be used before its **definition**. The compiler reads a file top to bottom and must know a function's signature before it sees a call. **Header files are collections of prototypes** (chapter 02).
- **`static`** on a function means "private to this file": nothing outside can call it. Most helpers in the project are `static`.
- **Arguments are passed by value**: the function gets a *copy*. Changing `x` inside `square` cannot affect the caller's variable. This matters for the next chapter: to let a function change the caller's variable you must pass its **address** (a pointer).
- A function can return only one value. To return several, C programs return a `struct` (a bundle of values), or fill in memory the caller supplies (via a pointer). Both patterns appear constantly.
- Local variables live only while the function runs; each call gets fresh ones. **A local variable that is never assigned contains garbage**, whatever bytes happened to be at that spot. Always initialise: `int count = 0;`.
- Functions can call themselves (**recursion**). `build_range` in `kdtree.c` calls itself on the left and right halves of the points.

### Scope in brief

A variable exists from its declaration to the end of the `{ }` block that contains it. A variable declared outside every function is a **global** and exists for the whole run. This project avoids globals (all state lives in `struct`s that you pass around) with one deliberate exception: a single flag in `mobile_scan.c` that the Ctrl+C handler sets.

---

## 7. Arrays

An **array** is a fixed number of values of the same type, stored one after another in memory.

```c
/* ex07_arrays.c */
#include <stdio.h>

int main(void)
{
    double vert_deg[4] = {-15, 1, -13, 3};   /* 4 elements, initialised */
    int zeros[6] = {0};                       /* {0} sets every element to 0 */

    for (int i = 0; i < 4; i++) {
        printf("vert_deg[%d] = %g\n", i, vert_deg[i]);
    }

    /* A 3x3 matrix stored as one flat array of 9, row-major. */
    double m[9] = {1, 2, 3,
                   4, 5, 6,
                   7, 8, 9};
    int r = 1, c = 2;
    printf("element (row %d, col %d) = %g\n", r, c, m[3 * r + c]);

    printf("array of 4 doubles is %zu bytes, %zu elements\n",
           sizeof vert_deg, sizeof vert_deg / sizeof vert_deg[0]);
    printf("zeros[5] = %d\n", zeros[5]);
    return 0;
}
```

```text
vert_deg[0] = -15
vert_deg[1] = 1
vert_deg[2] = -13
vert_deg[3] = 3
element (row 1, col 2) = 6
array of 4 doubles is 32 bytes, 4 elements
zeros[5] = 0
```

- `double a[4]` creates four `double`s numbered **0 to 3**. The element after the last (`a[4]`) is **not yours**.
- **C does not check array bounds.** Writing `a[10]` on a 4-element array silently reads or overwrites whatever is next to it in memory. That can corrupt other variables, crash, or appear to work. It is the source of a famous class of security bugs (buffer overflows). Every loop in this project is written so the index stays inside the array, and the sanitizers described in doc 07 were run precisely to catch violations.
- `= {0}` fills the *whole* array with zeros (the first element is 0, the rest default to 0). Without an initialiser a local array contains garbage.
- **2-D data in one flat array.** `Mat3` stores 9 numbers; element at row `r`, column `c` is `m[3*r + c]` (**row-major**: row 0 first, then row 1, ...). `icp.c` stores its 6x6 matrix as `A[6*r + c]`. The reason is simple and fast: one contiguous block of memory.
- `sizeof array / sizeof array[0]` gives the number of elements, but **only where the compiler still knows it is an array** (not after it has been passed to a function; see chapter 02).
- Array sizes in plain C must be constant. The project uses fixed sizes (`MAX_POINTS_PER_PACKET` = 384) where the maximum is known, and `malloc` (chapter 02) where it is not.

### Strings are arrays of `char`

There is no string type. A string is an array of characters **ending with a zero byte** (`'\0'`, the *terminator*).

```c
/* ex08_strings.c */
#include <stdio.h>
#include <string.h>

int main(void)
{
    char word[] = "LASF";                     /* 5 bytes: 'L' 'A' 'S' 'F' '\0' */
    printf("sizeof word = %zu, strlen = %zu\n", sizeof word, strlen(word));

    printf("same as \"LASF\"? %s\n", strcmp(word, "LASF") == 0 ? "yes" : "no");
    printf("same as \"LAS\"?  %s\n", strcmp(word, "LAS") == 0 ? "yes" : "no");

    char buf[16];
    snprintf(buf, sizeof buf, "scan %d", 42);  /* safe formatted write */
    printf("buf = \"%s\"\n", buf);
    return 0;
}
```

```text
sizeof word = 5, strlen = 4
same as "LASF"? yes
same as "LAS"?  no
buf = "scan 42"
```

- A literal like `"LASF"` occupies 5 bytes because of the hidden terminator. `strlen` counts the characters before it (4).
- **Never compare strings with `==`.** That compares *addresses*, not contents. Use `strcmp(a, b) == 0` (it returns 0 when equal). The command-line parser in `mobile_scan.c` does this for every option.
- **`snprintf(buffer, size, format, ...)`** writes formatted text into a buffer **without ever writing more than `size` bytes**. The older `sprintf` has no limit and is a notorious source of overflows. `pipeline_status_line` builds the once-a-second status message with `snprintf`.

---

## 8. A complete small program

Now a program that combines everything in this chapter: an array, a function, a loop, and decisions. It computes the mean and the largest value of some distance readings, ignoring zeros (the LiDAR's "no return"), exactly like the `if (!(dist > 0)) continue;` filter in `decode_lidar_packet`.

```c
/* ex09_stats.c */
#include <stdio.h>

/* Compute the mean and max of the non-zero entries.  Returns how many there were. */
static int stats(const double *values, int n, double *mean, double *max)
{
    int used = 0;
    double sum = 0.0, best = 0.0;
    for (int i = 0; i < n; i++) {
        if (!(values[i] > 0)) continue;       /* 0 means "no return": skip */
        sum += values[i];
        if (values[i] > best) best = values[i];
        used++;
    }
    *mean = used ? sum / used : 0.0;
    *max = best;
    return used;
}

int main(void)
{
    double ranges[8] = {2.0, 0.0, 3.5, 4.5, 0.0, 1.0, 0.0, 5.0};
    double mean, max;
    int used = stats(ranges, 8, &mean, &max);
    printf("%d valid of 8: mean %.3f m, max %.1f m\n", used, mean, max);
    return 0;
}
```

```text
5 valid of 8: mean 3.200 m, max 5.0 m
```

Two new things appear: `const double *values` and `double *mean`. Those `*` symbols are **pointers**, the most important idea in C and the subject of the next chapter. Notice what they allow: `stats` hands back *two* results (`mean` and `max`) by writing through the addresses the caller gave it (`&mean`, `&max`), plus a third as its return value.

---

## Check yourself

Try these before reading on. Answers are at the end of chapter 02.

1. What does `printf("%d\n", 9 / 4);` print? What about `9 / 4.0`?
2. A `uint8_t x = 200;` then `x = x + 100;` Which value does `x` hold, and is the behaviour defined?
3. Why does `for (int i = 0; i <= 4; i++)` over `double a[4]` cause trouble?
4. What is wrong with `if (name == "LASF")` when `name` is a `char` array?
5. Change `ex09_stats.c` so that it also reports the *smallest* valid reading.

---

## What to carry into the next chapter

- Types have exact sizes (`uint8_t`, `int32_t`, ...) and **meaning is not stored in the bits**: the type decides it.
- Integer division truncates; mixing in a `double` makes it floating-point.
- Arrays are unchecked, numbered from 0, and strings end in `'\0'`.
- Functions receive **copies** of their arguments, so to *change* something for the caller you pass its address. That is pointers, next.
