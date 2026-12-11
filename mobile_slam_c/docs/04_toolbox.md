# 04: The toolbox (`slam_math.c`, `pointcloud.c`, `kdtree.c`)

The Python program called numpy, scipy and Open3D for all of this. In C you build the tools yourself. Everything here is small, self-contained, and used by the later files, so it is worth understanding once.

> **C lessons in this file.** Memory management, structs passed around by value, tables built with bit operations, and recursion. If any of these feel new, read chapter 02 sections 3 and 4 first. New here: how to return arrays from functions, bit-packing keys, hash tables, and a recursive algorithm.


---

# Part A: `slam_math.h` and `slam_math.c`

## Memory that cannot fail quietly (lines 8–17)

```c
void *xmalloc(size_t bytes);
void *xcalloc(size_t count, size_t size);
void *xrealloc(void *ptr, size_t bytes);
```

`malloc(n)` asks the operating system for `n` bytes and returns a pointer to them, or `NULL` if there is no memory left. Forgetting to check for `NULL` is a classic bug: the program would crash later, far away from the cause. `xmalloc` wraps `malloc`: if it returns `NULL` we print a message and `abort()` right there. On a Pi with gigabytes of RAM, running out means something is badly wrong, so failing loudly beats limping on. (`xcalloc` also zero-fills the memory; `xrealloc` resizes a block, possibly moving it.)

> **C lesson: `void *`, `size_t`, and wrapping a function.**
>
> `malloc` returns a **`void *`**, a "pointer to something of unknown type". You assign it to a typed pointer (`double *p = (double *)malloc(...)`) so the compiler then knows how big each element is. `size_t` is the unsigned integer type for byte counts. The wrapper in `slam_math.c` is only a few lines, and is a good example of how C programmers centralise error handling:
>
> ```c
> static void *check_alloc(void *p, size_t bytes) {
>     if (!p && bytes) {
>         fprintf(stderr, "fatal: out of memory (asked for %zu bytes)\n", bytes);
>         abort();
>     }
>     return p;
> }
> void *xmalloc(size_t bytes) { return check_alloc(malloc(bytes ? bytes : 1), bytes); }
> ```
>
> - `fprintf(stderr, ...)` is `printf` to the *error* output stream. `abort()` ends the program immediately.
> - `bytes ? bytes : 1` avoids asking for zero bytes (for which `malloc` is allowed to return `NULL` even though nothing is wrong).
> - Callers never check for `NULL`: the check lives in **one** place. When you find yourself repeating the same check at every call, make a wrapper.


**Ownership rule used throughout the project:** whoever calls `xmalloc` (or a function that returns allocated memory) owns that block and must `free` it exactly once. When a function takes ownership of someone else's block, the header comment says so (for example `target_build` and `scan_assembler_add`).

## The basic types

```c
typedef struct { double x, y, z; } Vec3;
typedef struct { double m[9]; } Mat3;     /* row-major: element (row r, column c) is m[3*r + c] */
typedef struct { double x, y, z, w; } Quat;   /* scalar part LAST */
typedef struct { Mat3 R; Vec3 t; } Pose;      /* p_out = R*p + t */
```

- `Vec3`: a 3-vector, passed **by value** (24 bytes is cheap to copy). `v3_add(a, b)`, `v3_dot`, `v3_cross`, `v3_norm`... are `static inline` one-liners in the header so the compiler can paste them straight into the hot loops.
- `Mat3`: a 3×3 matrix stored as 9 numbers in **row-major** order: row 0 first, then row 1, then row 2. Element `(r, c)` is `m[3*r + c]`. Wrapping the array in a struct lets us pass and return matrices by value (C does not let you return a bare array).
- `Quat`: a quaternion, explained below.
- `Pose`: where a frame is: a rotation and a translation. `pose_apply(&T, p)` computes `R*p + t`.

The *dot product* `a·b = ax·bx + ay·by + az·bz` measures how much two arrows point the same way; the *cross product* `a×b` gives an arrow perpendicular to both, whose length is `|a||b|sin(angle)`. We use both constantly.

> **C lesson: C cannot return an array, but it can return a struct that holds one.**
>
> A function cannot return `double m[9]` directly. Wrapping the array in a struct (`Mat3`) gets around that, and also lets you pass and assign matrices by value, which copies the array inside. Run this small version with 2×2 matrices:
>
> ```c
> /* ex20_return_array.c */
> #include <stdio.h>
>
> typedef struct { double m[4]; } Mat2;      /* 2x2, row-major */
>
> static Mat2 mat2_mul(Mat2 a, Mat2 b)
> {
>     Mat2 r;
>     for (int i = 0; i < 2; i++)
>         for (int j = 0; j < 2; j++)
>             r.m[2 * i + j] = a.m[2 * i] * b.m[j] + a.m[2 * i + 1] * b.m[2 + j];
>     return r;
> }
>
> int main(void)
> {
>     Mat2 a = {{1, 2, 3, 4}};               /* outer braces: the struct; inner braces: its array */
>     Mat2 id = {{1, 0, 0, 1}};
>     Mat2 p = mat2_mul(a, id);
>     printf("%g %g\n%g %g\n", p.m[0], p.m[1], p.m[2], p.m[3]);
>
>     Mat2 c = a;                            /* the array inside is copied too */
>     c.m[0] = 99;
>     printf("a.m[0]=%g c.m[0]=%g\n", a.m[0], c.m[0]);
>     return 0;
> }
> ```
>
> ```text
> 1 2
> 3 4
> a.m[0]=1 c.m[0]=99
> ```
>
> The double braces in `Mat3 K = {{0, -rv.z, ...}}` in the code below are the same thing. `static inline` on the vector functions means "private to this file, and please paste the body into the caller": a function call costs a few instructions, which matters when `v3_add` is called millions of times per scan.


## Rotations in three costumes

A rotation in 3-D can be written three ways, and this file converts between them.

1. **Matrix** (`Mat3`): 9 numbers. Rotating a point is `R * p`; combining two rotations is a matrix product. Easy to apply to many points. Gets slightly "unorthogonal" if you multiply it thousands of times.
2. **Rotation vector** (a `Vec3`): the direction is the **axis** you spin about, the length is the **angle** in radians. `(0, 0, 0.5)` means "0.5 rad about z". Perfect for *small* changes: angular velocity × time is already a rotation vector.
3. **Quaternion** (`Quat`): 4 numbers `(x, y, z, w)` with `x² + y² + z² + w² = 1`. For a rotation of angle θ about unit axis `u`: `(u·sin(θ/2), cos(θ/2))`. It is compact, multiplies quickly, never has the "gimbal lock" problem of roll/pitch/yaw angles, and, importantly, interpolates well.

### `mat3_from_rotvec` (lines 56–71): Rodrigues' formula

```c
double th2 = v3_dot(rv, rv), th = sqrt(th2);
double a, b; /* R = I + a*[rv]x + b*[rv]x^2 */
if (th < 1e-4) {
    a = 1.0 - th2 / 6.0;
    b = 0.5 - th2 / 24.0;
} else {
    a = sin(th) / th;
    b = (1.0 - cos(th)) / th2;
}
Mat3 K = {{0, -rv.z, rv.y, rv.z, 0, -rv.x, -rv.y, rv.x, 0}}; /* cross-product matrix */
Mat3 K2 = mat3_mul(K, K);
Mat3 R = mat3_identity();
for (int i = 0; i < 9; i++) R.m[i] += a * K.m[i] + b * K2.m[i];
```

`K` is the *cross-product matrix*: multiplying by `K` is the same as taking `rv × v`. **Rodrigues' formula** says the matrix for "rotate by angle θ about axis `rv/θ`" is `I + (sin θ / θ) K + ((1 − cos θ) / θ²) K²`. Near θ = 0 those fractions are 0/0, so for tiny angles we use their Taylor series instead (`1 − θ²/6` and `½ − θ²/24`). Numerical analysts do this everywhere: *never let a formula divide zero by zero*.

### Quaternions

```c
Quat quat_mul(Quat a, Quat b)    /* lines 81-88 */
```

`quat_mul(a, b)` is the quaternion for "rotate by `b`, then by `a`" (the same order as matrix multiplication `A*B`). `quat_conj(q)` flips the sign of the vector part and is the **inverse** rotation (for a unit quaternion).

> **C lesson: no operators for your own types, and no namespaces.**
>
> Python lets you write `q1 * q2` for quaternions (the library defines what `*` means). C does not allow you to redefine operators, so every operation is a **function call**: `quat_mul(a, b)`, `v3_add(a, b)`. And since C has no namespaces, two modules could both want a function called `add`. The convention is to put the type's name in front: `v3_` for vectors, `mat3_` for matrices, `quat_` for quaternions, `imu_` for the IMU filter. When you read a name like `mat3_apply_t`, the prefix tells you which module it belongs to, so you know where to look.


```c
Vec3 quat_rotate(Quat q, Vec3 v) {            /* lines 102-108 */
    Vec3 u = v3(q.x, q.y, q.z);
    Vec3 uv = v3_cross(u, v);
    Vec3 uuv = v3_cross(u, uv);
    return v3_add(v, v3_scale(v3_add(v3_scale(uv, q.w), uuv), 2.0));
}
```

Rotating a vector by a quaternion: `v' = v + 2w(u×v) + 2u×(u×v)`, with `u` the vector part. Two cross products and a few multiplies; cheaper than building a matrix for one vector.

```c
Quat quat_from_rotvec(Vec3 rv) {              /* lines 110-115 */
    double th = v3_norm(rv);
    double k = (th < 1e-8) ? 0.5 - th * th / 48.0 : sin(th / 2.0) / th;
    Quat q = {rv.x * k, rv.y * k, rv.z * k, cos(th / 2.0)};
    return q;
}
```

Axis × sin(θ/2) for the vector part and cos(θ/2) for the scalar. `sin(θ/2)/θ` is multiplied by `rv` (whose length is θ) to give `axis·sin(θ/2)`. Again a Taylor series for tiny θ.

```c
Vec3 quat_to_rotvec(Quat q) {                 /* lines 117-123 */
    if (q.w < 0) { q.x = -q.x; q.y = -q.y; q.z = -q.z; q.w = -q.w; } /* take the short way round */
    double s = sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (s < 1e-12) return v3(2.0 * q.x, 2.0 * q.y, 2.0 * q.z);
    double k = 2.0 * atan2(s, q.w) / s;
    return v3(q.x * k, q.y * k, q.z * k);
}
```

The inverse. Note `q` and `−q` are the *same* rotation (the quaternion "double cover"), so we flip the sign if needed to make `w ≥ 0`: that picks the rotation of angle at most 180°. The angle is `2·atan2(|vector part|, w)`: `atan2` is the robust way to recover an angle from a sine and a cosine, even when one is near zero.

> **C lesson: a by-value parameter is your own copy.**
>
> `quat_to_rotvec(Quat q)` assigns to `q.x`, `q.y`, ... inside the function (flipping the sign). That is legal and harmless: `q` is a *copy* of the caller's quaternion (chapter 01), so the caller's value is untouched. If the parameter had been `Quat *q`, the same assignments would have changed the caller's quaternion.


### `quat_from_mat3` (lines 125–155)

Converting a matrix to a quaternion has a trap: the obvious formula divides by `w`, which can be zero (a 180° rotation). The standard cure (Shepperd's method) looks at the trace (`m00 + m11 + m22`) and at which diagonal element is largest, then picks the formula that divides by the *largest* of the four candidates. That is the four-branch `if / else if` you see. `quat_to_mat3` is the direct expansion. `mat3_to_rotvec` is simply `quat_to_rotvec(quat_from_mat3(R))`; it is how ICP turns a rotation matrix into the "rotation error" vector.

### `quat_slerp` (lines 165–179)

```c
double d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
if (d < 0) { b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w; d = -d; } /* shortest arc */
double wa, wb;
if (d > 0.9995) {
    wa = 1.0 - t;
    wb = t;
} else {
    double th = acos(d), s = sin(th);
    wa = sin((1.0 - t) * th) / s;
    wb = sin(t * th) / s;
}
Quat r = {wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z, wa * a.w + wb * b.w};
return quat_normalize(r);
```

**Slerp** (spherical linear interpolation) finds the orientation a fraction `t` of the way from `a` to `b`, following the shortest arc at constant angular speed. Think of quaternions as points on a 4-D unit sphere: `d` (the dot product) is the cosine of the angle between them, and the two weights `sin((1−t)θ)/sinθ` and `sin(tθ)/sinθ` slide along the great-circle arc. If the two are almost identical (`d > 0.9995`) the arc is tiny and a plain linear blend is accurate and avoids dividing by `sin θ ≈ 0`. This is how we ask the IMU history "which way were we facing *between* two samples?" (doc 05).

### `quat_taking` (lines 193–203)

The smallest rotation that turns unit arrow `u` into unit arrow `v`. The cross product `u × v` is perpendicular to both, so it is the axis; its length is `sin(angle)`; the dot product is `cos(angle)`. Two special cases: pointing the same way (identity) or exactly opposite (the axis is undefined, so any perpendicular axis works, turned by 180°). Used at start-up to compute the initial tilt from gravity.

### `quat_from_euler_xyz` (lines 186–191)

Builds the rotation "roll about x, then pitch about y, then yaw about z, all about the *fixed* axes". As a matrix that is `Rz(yaw) · Ry(pitch) · Rx(roll)`, which is `qz * qy * qx`. It converts the `--imu-rpy-deg` command-line option into the IMU mounting rotation.

## A linear solver: `lin_solve` (lines 214–241)

ICP needs to solve a 6×6 system `A x = b` (doc 06). The classic method is **Gaussian elimination**:

```c
for (int col = 0; col < n; col++) {
    int piv = col; /* pick the largest entry in this column as the pivot (numerical safety) */
    for (int r = col + 1; r < n; r++)
        if (fabs(A[r * n + col]) > fabs(A[piv * n + col])) piv = r;
    if (fabs(A[piv * n + col]) < 1e-300) return 0;
    ...swap rows col and piv...
    for (int r = col + 1; r < n; r++) { /* eliminate below the pivot */
        double f = A[r * n + col] / A[col * n + col];
        for (int c = col; c < n; c++) A[r * n + c] -= f * A[col * n + c];
        b[r] -= f * b[col];
    }
}
```

For each column, subtract a multiple of the "pivot row" from the rows below so that column becomes zeros: the system becomes *triangular*. Choosing the largest available pivot (**partial pivoting**) avoids dividing by tiny numbers, which would amplify rounding error. Then **back-substitution** solves from the last unknown upward:

```c
for (int r = n - 1; r >= 0; r--) {
    double s = b[r];
    for (int c = r + 1; c < n; c++) s -= A[r * n + c] * b[c];
    b[r] = s / A[r * n + r];
}
```

The matrix is passed as a flat array (`A[r * n + c]` is row `r`, column `c`) and **destroyed** in the process; the answer overwrites `b`. The function returns `0` if the matrix is singular (no unique solution). With the priors that ICP adds, that cannot happen in practice, but the check costs nothing.

> **C lesson: in-place algorithms and swapping.**
>
> `lin_solve(double *A, double *b, int n)` receives only two addresses. It reads and writes the caller's arrays *directly*, which is why it "destroys" `A` and puts the answer in `b`. There is no copy and no return array: the caller's memory is the workspace. `A[r * n + c]` is the flat-index formula from chapter 01.
>
> Swapping two values needs a temporary, in the same way as `swap_ptr` in chapter 02:
>
> ```c
> /* sketch: swapping two matrix entries */
> double tmp = A[col * n + c];
> A[col * n + c] = A[piv * n + c];
> A[piv * n + c] = tmp;
> ```
>
> Doing this for each column swaps two rows. `fabs` (absolute value of a `double`, from `<math.h>`) is used to compare sizes of pivots. Note `abs` is for `int`: using the wrong one silently truncates.


## Eigenvectors of a 3×3 symmetric matrix: `sym3_eigen` (lines 243–286)

To find a surface normal (doc 06) we need the direction in which a cloud of points varies *least*. That is the eigenvector, with the smallest eigenvalue, of the points' 3×3 **covariance matrix**. The covariance matrix is symmetric, which allows a simple, very reliable method: the **Jacobi method**.

The idea: any single off-diagonal entry `a[p][q]` can be wiped out by one carefully chosen rotation in the p–q plane. Wiping one entry disturbs the others a little, but the total size of the off-diagonal part always shrinks. Sweep through the three pairs (0,1), (0,2), (1,2) a few times and the matrix becomes diagonal; the diagonal entries are the eigenvalues, and the rotations we applied, multiplied together (matrix `v`), have the eigenvectors as columns.

```c
double theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
double t = (theta >= 0 ? 1.0 : -1.0) / (fabs(theta) + sqrt(theta * theta + 1.0));
double c = 1.0 / sqrt(t * t + 1.0), s = t * c;
```

These three lines compute the cosine `c` and sine `s` of the rotation that zeroes `a[p][q]` (choosing the smaller of the two possible angles keeps it stable). After 2–5 sweeps the off-diagonal part is at rounding-error level and the loop ends. A tiny bubble sort puts the eigenvalues in ascending order, so column 0 of `evecs` is the "least variation" direction. The unit test checks it against a matrix with known eigenvalues 1, 2, 4.

> **C lesson: real 2-D arrays.**
>
> `sym3_eigen` declares `double a[3][3], v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};`, a true two-dimensional array, indexed `a[row][col]`. In memory it is the same 9 doubles in row-major order as the flat `Mat3` (`m[3*row + col]`); the only difference is the notation. Both styles appear: use `[r][c]` for clarity when sizes are fixed and small, and a flat array plus `n` when the size is a parameter (a 2-D array's column count must be known at compile time).


---

# Part B: `pointcloud.h` and `pointcloud.c`

## `PointCloud`: an array that can grow (lines 15–21)

```c
typedef struct { Vec3 *p; size_t n, cap; } PointCloud;

void pc_push(PointCloud *pc, Vec3 p) {
    if (pc->n == pc->cap) { /* full: double the capacity (amortised O(1) per push) */
        pc->cap = pc->cap ? pc->cap * 2 : 1024;
        pc->p = (Vec3 *)xrealloc(pc->p, pc->cap * sizeof(Vec3));
    }
    pc->p[pc->n++] = p;
}
```

numpy let you build an N×3 array. In C a growable array is three fields: a pointer to the memory (`p`), how many points are stored (`n`), and how many slots are allocated (`cap`, the *capacity*). When it fills up, double the capacity with `realloc`. Doubling (instead of growing by one each time) means each point is copied only a couple of times on average, so appending N points costs O(N) in total.

> **C lesson: the growable array in three lines.**
>
> You saw `DoubleList` in chapter 02 (`ex14_growable.c`); `PointCloud` is the same thing for `Vec3`. In `pc->p[pc->n++] = p;` read from the outside in: `pc->p` is the array, `[pc->n++]` picks element `n` *and then* increments `n`, and `= p` stores the point. And `pc->cap ? pc->cap * 2 : 1024` is "if the capacity is non-zero, double it; otherwise start at 1024", because zero is false in C (chapter 01).


`pc_free` releases the memory; `pc_clear` just sets `n = 0` and keeps the memory for reuse.

## `VoxelGrid`: thinning and storing points

A **voxel** is a small cube. The grid divides space into cubes of one size (say 10 cm) and, for each cube that contains points, keeps the **sum** of their coordinates and a **count**. The centroid (sum ÷ count) is the single averaged point that represents that cube. Used three ways in this program:

- thinning a scan before registration (15 cm cubes),
- thinning the local map into an ICP target (15 cm),
- **storing the map itself** (10 cm cubes).

You cannot make a 3-D array that covers a whole building at 10 cm resolution, so the grid is a **hash table** that stores only the occupied cubes.

```c
typedef struct {
    int64_t key;     /* packed cube coordinates, or -1 if the slot is empty */
    double sx, sy, sz;
    uint32_t count;
} VoxelCell;
```

### The key: three integers in one (lines 52–57)

```c
int64_t ix = (int64_t)floor(p.x / size) + CELL_OFFSET;
...
return (ix & CELL_MASK) | ((iy & CELL_MASK) << CELL_BITS) | ((iz & CELL_MASK) << (2 * CELL_BITS));
```

A point at x = 0.37 m with 0.1 m cubes is in cube number `floor(3.7) = 3`. We do that for x, y and z. To use the three integers as one lookup key we **pack** them into a single 64-bit number: 21 bits each, side by side. Negative cube numbers are made positive by adding an offset (2²⁰), and `& CELL_MASK` keeps 21 bits. 21 bits means 2,097,152 cubes per axis, which at 10 cm is over 200 km: more than enough. Because the top bit of the key is never used, the key is always ≥ 0, so `-1` can safely mean "empty slot".

> **C lesson: packing three numbers into one with shifts and masks.**
>
> The key is built with `<<` and `|`, and read back with `>>` and `&`, exactly like the byte readers of doc 03, but 21 bits at a time. Run this to see the round trip:
>
> ```c
> /* ex22_pack.c */
> #include <stdio.h>
> #include <stdint.h>
> #include <math.h>
>
> #define BITS 21
> #define MASK ((1LL << BITS) - 1)          /* 21 ones: 0x1FFFFF */
> #define OFFSET (1LL << (BITS - 1))        /* 2^20: makes negative cube numbers positive */
>
> static int64_t pack(double x, double y, double z, double size)
> {
>     int64_t ix = (int64_t)floor(x / size) + OFFSET;
>     int64_t iy = (int64_t)floor(y / size) + OFFSET;
>     int64_t iz = (int64_t)floor(z / size) + OFFSET;
>     return (ix & MASK) | ((iy & MASK) << BITS) | ((iz & MASK) << (2 * BITS));
> }
>
> static void unpack(int64_t key, int64_t *ix, int64_t *iy, int64_t *iz)
> {
>     *ix = (key & MASK) - OFFSET;
>     *iy = ((key >> BITS) & MASK) - OFFSET;
>     *iz = ((key >> (2 * BITS)) & MASK) - OFFSET;
> }
>
> int main(void)
> {
>     int64_t key = pack(0.37, -1.25, 2.05, 0.1);
>     int64_t a, b, c;
>     unpack(key, &a, &b, &c);
>     printf("cube numbers: %lld %lld %lld\n", (long long)a, (long long)b, (long long)c);
>     printf("key is %s\n", key >= 0 ? "non-negative" : "negative");
>     return 0;
> }
> ```
>
> ```text
> cube numbers: 3 -13 20
> key is non-negative
> ```
>
> - `1LL << 21` uses a 64-bit `1`. With a plain `1` (an `int`) shifting by 21 is fine, but shifting by 42 would be undefined behaviour, so every constant that gets shifted far is written with `LL`.
> - `floor(-12.5)` is `-13`, not `-12`: `floor` rounds toward minus infinity. Truncation (`(int)-12.5`) rounds toward zero and gives `-12`, so everything between -1 and +1 cube would fall into cube 0, a cube twice the normal size at the origin. This is why the code uses `floor`.
> - The offset makes every cube number positive, `& MASK` guarantees 21 bits (no negative number can spill into its neighbour's bits), and the three results sit side by side: 21 + 21 + 21 = 63 bits, which fits in an `int64_t` and leaves the sign bit clear, so `key >= 0` always.


### The hash table (lines 61–67 and 78–87)

```c
uint64_t h = (uint64_t)key * 0x9E3779B97F4A7C15ULL;
h ^= h >> 32;
size_t i = (size_t)h & (cap - 1);
while (cells[i].key != EMPTY_KEY && cells[i].key != key) i = (i + 1) & (cap - 1);
return i;
```

A **hash function** scrambles the key into a slot number so that neighbouring cubes do not land in neighbouring slots. Here: multiply by a large odd constant (the 64-bit "golden ratio" number) to mix the bits, then XOR the top half down into the bottom half so *every* bit of the key influences the slot. (My first version only used the middle bits and left cubes that differ only in height all in the same place; the fold fixes that.)

The table's size `cap` is always a power of two, so "`h` modulo `cap`" is just `h & (cap - 1)`, a single AND instruction.

Two different keys can land on the same slot (a *collision*). We use **linear probing**: if the slot is taken by a different key, try the next one, wrapping at the end. `find_slot` walks forward until it finds either the wanted key (the cube exists) or an empty slot (it does not, and this is where to insert it).

> **C lesson: a hash table with linear probing, in miniature.**
>
> Eight slots, integer keys, `-1` meaning "empty". `& (CAP - 1)` is the "modulo a power of two" trick from the text above:
>
> ```c
> /* ex21_hash.c */
> #include <stdio.h>
> #include <stdint.h>
>
> #define CAP 8                        /* a power of two */
> #define EMPTY (-1)
>
> static int64_t keys[CAP];
>
> static size_t find_slot(int64_t key)
> {
>     size_t i = (size_t)key & (CAP - 1);          /* "key modulo CAP" with a single AND */
>     while (keys[i] != EMPTY && keys[i] != key)   /* occupied by someone else: try the next slot */
>         i = (i + 1) & (CAP - 1);                 /* wrap around at the end */
>     return i;
> }
>
> int main(void)
> {
>     for (int i = 0; i < CAP; i++) keys[i] = EMPTY;
>
>     int64_t to_insert[] = {3, 11, 19, 5};        /* 3, 11 and 19 all want slot 3 */
>     for (size_t k = 0; k < sizeof to_insert / sizeof to_insert[0]; k++) {
>         size_t s = find_slot(to_insert[k]);
>         keys[s] = to_insert[k];
>         printf("key %2lld -> slot %zu\n", (long long)to_insert[k], s);
>     }
>     printf("lookup of 19 finds slot %zu; key 27 would go in slot %zu\n", find_slot(19), find_slot(27));
>     return 0;
> }
> ```
>
> ```text
> key  3 -> slot 3
> key 11 -> slot 4
> key 19 -> slot 5
> key  5 -> slot 6
> lookup of 19 finds slot 5; key 27 would go in slot 7
> ```
>
> Follow the probing: 3, 11 and 19 all hash to slot 3, so each takes the next free slot. Key 5 wants slot 5 (taken by 19), so it moves on to 6. Key 27 also wants slot 3, and has to walk through 3, 4, 5 and 6 before it reaches the empty slot 7. That walk is the cost of collisions; keeping the table at most half full (as `voxelgrid_add` does) keeps the walks short. The same code works whatever the key type, as long as there is a spare value that means "empty". For the real grid it is `-1`, which is why the packed key must never be negative.


```c
void voxelgrid_add(VoxelGrid *g, Vec3 p) {
    if ((g->used + 1) * 2 > g->cap) table_grow(g); /* keep the table at most half full */
    ...
    c->sx += p.x;  c->sy += p.y;  c->sz += p.z;  c->count++;
}
```

Adding a point: find its slot; if new, claim it; add the coordinates to the running sums. Probing stays fast only if the table is mostly empty, so when it is half full, `table_grow` allocates a table twice the size and **re-inserts every entry** (positions depend on `cap`, so you cannot just copy the array). Average cost per point: O(1), whatever the map size.

`voxelgrid_to_cloud` walks every slot and, for each occupied one, appends `sum / count` to a `PointCloud`.

---

# Part C: `kdtree.h` and `kdtree.c`

ICP asks, thousands of times per iteration, "which map point is closest to *this* location?" Checking every map point would take far too long. A **k-d tree** answers in roughly log(n) steps.

## The idea

Take all the points. Choose an axis (x, y or z) and split them at the **median** along it: half the points on each side. Make the median point the tree's root, then do the same to each half. The result is a balanced binary tree where every node is a point and a splitting plane.

We do not build node objects. Instead the tree is stored **implicitly** in one array of point indices, `idx[]`, arranged so that for any range `[lo, hi)` the middle element `mid = lo + (hi - lo) / 2` is that range's root, `[lo, mid)` is the left subtree and `[mid+1, hi)` the right. A second small array, `axis[]`, remembers which axis each node split on. No pointers, no per-node allocation: just two arrays. (The tree does not copy the points; `KdTree.pts` points at the caller's array, which must stay alive.)

> **C lesson: recursion, and a tree with no pointers.**
>
> A function may call itself. Each call works on a smaller piece of the problem, with a base case that stops. This program searches a sorted array the way the k-d tree is laid out: the middle element of a range is the "root", the left part is the left subtree and the right part the right subtree, with no node objects:
>
> ```c
> /* ex23_implicit_tree.c */
> #include <stdio.h>
>
> static int find(const int *a, int lo, int hi, int target, int *steps)
> {
>     if (lo >= hi) return -1;                 /* base case: empty range */
>     (*steps)++;
>     int mid = lo + (hi - lo) / 2;
>     if (a[mid] == target) return mid;
>     if (target < a[mid]) return find(a, lo, mid, target, steps);   /* left:  [lo, mid)    */
>     return find(a, mid + 1, hi, target, steps);                    /* right: [mid+1, hi)  */
> }
>
> int main(void)
> {
>     int a[15] = {2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47};
>
>     int steps = 0;
>     int where = find(a, 0, 15, 37, &steps);
>     printf("37 is at index %d, found in %d steps (a plain scan needs 12)\n", where, steps);
>
>     steps = 0;
>     where = find(a, 0, 15, 40, &steps);
>     printf("40 gives %d after %d steps\n", where, steps);
>     return 0;
> }
> ```
>
> ```text
> 37 is at index 11, found in 2 steps (a plain scan needs 12)
> 40 gives -1 after 4 steps
> ```
>
> - `lo + (hi - lo) / 2` finds the middle without the overflow that `(lo + hi) / 2` can cause with big indexes.
> - `(*steps)++` increments the *caller's* counter through the pointer. The brackets matter: `*steps++` would move the pointer instead.
> - Halving each time is why a tree of 15 items needs at most 4 steps. A k-d tree does the same thing in three dimensions, choosing which coordinate to split on at each level. A balanced tree of 150,000 points is only about 17 levels deep, so a search visits a few dozen points instead of all 150,000.
> - Every recursive call uses some stack space. Depth here is about log₂(n), so recursion is safe. Recursion that goes as deep as the *data* (a linked list of a million items) would overflow the stack.


## Building: `build_range` and `select_kth` (lines 11–61)

```c
double ex = mx.x - mn.x, ey = mx.y - mn.y, ez = mx.z - mn.z;
int axis = (ex >= ey && ex >= ez) ? 0 : (ey >= ez ? 1 : 2);
int mid = lo + (hi - lo) / 2;
select_kth(t->pts, t->idx, axis, lo, hi - 1, mid);
t->axis[mid] = (unsigned char)axis;
build_range(t, lo, mid);
build_range(t, mid + 1, hi);
```

Split along the axis where the points are most spread out. `select_kth` is **quickselect**: it rearranges `idx[lo..hi]` so that position `mid` holds the element that would be there if the whole range were sorted by that coordinate, with everything smaller before it and everything larger after it. It does this without fully sorting (average cost O(n), versus O(n log n) to sort):

```c
double pivot = coord(pts[idx[k]], axis);
int i = lo, j = hi;
do {
    while (coord(pts[idx[i]], axis) < pivot) i++;
    while (pivot < coord(pts[idx[j]], axis)) j--;
    if (i <= j) {
        int tmp = idx[i]; idx[i] = idx[j]; idx[j] = tmp;
        i++;
        j--;
    }
} while (i <= j);
if (j < k) lo = i;
if (k < i) hi = j;
```

Pick a pivot value, then sweep inward from both ends swapping elements that are on the wrong side, so smaller ones end up left and larger ones right. Then keep working only on the side that contains position `k`. This form (by Niklaus Wirth) copes well with many equal coordinates, which matters because a flat wall has thousands of points with the *same* x. Recursing into the two halves finishes the tree.

## Nearest neighbour: `nn_search` (lines 78–98)

```c
Vec3 p = t->pts[pi];
Vec3 d = v3_sub(s->q, p);
double d2 = v3_dot(d, d);
if (d2 < s->best_d2) { s->best_d2 = d2; s->best = pi; }

int axis = t->axis[mid];
double diff = coord(s->q, axis) - coord(p, axis);
if (diff < 0) {
    nn_search(t, lo, mid, s);
    if (diff * diff < s->best_d2) nn_search(t, mid + 1, hi, s);
} else {
    nn_search(t, mid + 1, hi, s);
    if (diff * diff < s->best_d2) nn_search(t, lo, mid, s);
}
```

At each node: consider the node's own point, then descend into the side of the splitting plane the query is on (the likely home of the nearest point). On the way back up, ask: *could a closer point be on the other side?* A point on the far side is at least `|diff|` away (the distance from the query to the splitting plane). If that is already farther than our best, the entire other half can be skipped without looking at it. That skipping (**pruning**) is what makes the search fast.

The search starts with `best_d2 = max_dist²`, so it returns nothing (−1) unless there is a point closer than `max_dist`. That is exactly the "correspondence distance" ICP needs. We compare *squared* distances everywhere to avoid square roots.

## k nearest neighbours: `knn_search` (lines 129–147)

The surface-normal estimator needs *several* neighbours of a point (up to 30, within a radius). The search is the same, but instead of one best it keeps a small sorted list (`knn_insert`, a simple insertion sort into arrays of length `k`) and tightens its search radius to the current k-th best distance once the list is full. The result is the closest `k` points inside the radius, nearest first.

Both queries are checked in the unit tests against a brute-force search over 3,000 random points (including many with equal coordinates).
