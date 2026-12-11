# 05: Knowing which way you're facing (`imu.h`, `imu.c`)

---

## Background: what the two IMU sensors can and cannot tell you

**Gyroscope** → rotation *rate* (degrees/s). To get an angle you **integrate** (add up rate × time):

```
angle_new = angle_old + rate × dt
```

Good: smooth, fast, accurate over a second or two.
Bad: every gyro has a small constant error even when perfectly still, called **bias** (say 0.5°/s). Integrating a constant error gives an angle that grows forever, a ramp. After a minute that is 30° of fake rotation. This is **drift**.

**Accelerometer** → measures *specific force*. When the board is still it feels gravity pushing "up", so it measures an arrow pointing at the sky. If you know where the sky is in the board's own axes you know the board's **roll and pitch** (tilt), with no drift, ever.
Bad: noisy, and fooled when you accelerate (moving it adds to the gravity arrow). And it says nothing about **yaw** (heading): spinning flat on a table does not change which way gravity points.

**The trick (a "complementary filter")**: trust the gyro in the short term (smooth), and let gravity gently pull the answer back in the long term (drift-free). The gyro and accelerometer *complement* each other.

Yaw cannot be corrected by gravity, so it still drifts slowly. The LiDAR scan matching fixes yaw later.

> **C lessons in this file.** Structs that act like objects, careful allocation, and unsigned-number traps. Also two useful algorithms: a history buffer, and binary search.


---

## The state: `ImuOrientation` (in `imu.h`)

```c
typedef struct {
    /* configuration */
    Quat R_bi;              /* IMU axes -> scanner base axes (the "extrinsic") */
    int init_samples;       /* still samples to average at start-up */
    double kp;              /* how strongly gravity pulls the estimate (1/s) */
    double accel_tol;       /* trust the accelerometer only if | |a| - g | < this (m/s^2) */
    size_t history_cap;

    /* filter state */
    int ready;              /* start-up calibration finished? */
    Vec3 bias;              /* gyro bias, rad/s, base frame */
    Quat rot;               /* current orientation, base -> world */
    int has_last;
    double last_t;
    ...
    /* history: timestamps and orientations, oldest first */
    double *hist_t;
    Quat *hist_q;
    size_t hist_n;
} ImuOrientation;
```

Everything the filter remembers lives in this one struct, so you can have as many independent filters as you like and there are no global variables. (In Python this was a class; in C it is a struct plus the functions that take a pointer to it as the first argument: `imu_add_sample(imu, ...)`. The same pattern recurs in every module.)

> **C lesson: object-style C.**
>
> C has no classes. The convention that replaces them has four parts, and you will see it in every module of this project:
>
> 1. A **struct** holds all the state (`ImuOrientation`).
> 2. An **`x_init(&obj, ...)`** function sets it up. There is no automatic constructor: if you forget to call it, the fields hold garbage.
> 3. **Functions take a pointer to the struct as their first argument** (`imu_add_sample(imu, ...)`). This is what Python hides in `self`.
> 4. An **`x_free(&obj)`** function releases anything the struct allocated. Forgetting it leaks memory; there is no destructor to do it for you.
>
> Because the state is in a struct rather than in global variables, you can have as many independent filters as you like, and tests can create a fresh one for each case.


- `R_bi` is the **extrinsic**: how the IMU chip is mounted relative to the scanner base. If the chip's x axis does not point where the base's x axis does, this rotation fixes it. Default: identical axes.
- `rot` is the current best orientation estimate: it rotates a vector from the **base frame** into the **world frame**.
- `hist_t` / `hist_q` store **every estimate with its timestamp**. That history is what lets the mapper ask later, "which way were we facing at exactly time t?"

## `imu_init` and `imu_free` (lines 8–26)

```c
memset(imu, 0, sizeof *imu);
imu->R_bi = extrinsic;
imu->init_samples = 100;
imu->kp = 1.0;
imu->accel_tol = 1.5;
imu->history_cap = 12000; /* ~2 minutes at 100 Hz */
imu->rot = quat_identity();
imu->hist_t = (double *)xmalloc((imu->history_cap + 1) * sizeof(double));
imu->hist_q = (Quat *)xmalloc((imu->history_cap + 1) * sizeof(Quat));
```

`memset(..., 0, ...)` sets every byte of the struct to zero first, so nothing is left uninitialised. Then the settings, and **two arrays allocated once** with room for the whole history. `imu_free` releases them. Allocating the maximum size up front (instead of growing) means no allocation ever happens while data is streaming in, which is the usual embedded habit: memory use is bounded and predictable.

> **C lesson: `sizeof *imu`, and "count times element size".**
>
> `memset(imu, 0, sizeof *imu)` means "fill the object that `imu` points at with zero bytes". The size is written `sizeof *imu`, the size of *what the pointer points to*. A common mistake is `sizeof(imu)`, the size of the pointer itself (8 bytes), which would zero only the first 8 bytes and leave the rest as garbage. Writing `sizeof *imu` also stays correct if the struct later grows.
>
> The same rule gives the allocation size: `xmalloc((n) * sizeof(double))` is "room for `n` doubles", **element count × element size**. If you forget the `sizeof`, you will allocate `n` *bytes* and write far past the end.


`first_time` and `last_time` (`imu_first_time`, `imu_last_time`) return the time range covered by the history, or ±infinity when it is empty. The pipeline uses them to know whether the IMU data for a given scan has arrived yet.

## `imu_add_sample` (lines 64–90): the filter

```c
Vec3 a = quat_rotate(imu->R_bi, accel_mps2);
Vec3 w = quat_rotate(imu->R_bi, v3_scale(gyro_dps, SLAM_PI / 180.0));
```

Rotate the raw readings from the IMU's axes into the base's axes, and convert the gyro from degrees/s to **radians/s** (the unit the maths wants).

```c
if (!imu->ready) {
    init_step(imu, t, a, w);
    return;
}
```

Until the start-up calibration finishes, samples only feed the calibration.

```c
double dt = t - imu->last_t;
if (dt <= 0) return; /* out-of-order / duplicate sample */
imu->last_t = t;
if (dt > 0.2) dt = 0.2; /* after a dropout, don't integrate a huge step */
```

Time since the previous sample. Zero or negative means UDP reordered or duplicated it: ignore. If a burst of packets was lost, `dt` might be huge; we clamp to 0.2 s so we do not integrate a big step that did not truly happen.

> **C lesson: guard clauses and clamping.**
>
> Functions that return `void` can still end early with a bare `return;`. Checking for the bad cases *first* and leaving immediately keeps the main path free of deep nesting:
>
> ```csnip
> if (dt <= 0) return;      /* out-of-order sample: ignore */
> if (dt > 0.2) dt = 0.2;   /* clamp: limit a value to a maximum */
> ```
>
> "Clamp" is a very common idea in embedded code: sensors glitch, packets get lost, and one bad value must not be allowed to wreck the state. Look for it in `imu_rotation_at` (a time outside the history is clamped to the nearest end) and in the mapper (`dt` is clamped to 0 to 1 s).


```c
Vec3 wc = v3_sub(w, imu->bias); /* bias-corrected rotation rate */
double an = v3_norm(a);
if (fabs(an - GRAVITY) < imu->accel_tol) {
```

`wc` ("corrected w") is the gyro reading minus the measured bias. The accelerometer is only trusted when the total acceleration is close to 1 g (within 1.5 m/s²). If it reads far from 9.8 you are accelerating or shaking it, so the "up" arrow is polluted and we skip the correction.

```c
Vec3 up_pred = quat_rotate(quat_conj(imu->rot), v3(0, 0, 1)); /* where we THINK up is, in body axes */
Vec3 up_meas = v3_scale(a, 1.0 / an);                         /* where the accelerometer says up is */
wc = v3_add(wc, v3_scale(v3_cross(up_meas, up_pred), imu->kp)); /* spin the estimate toward measured up */
```

This is the heart of the filter (the **Mahony** algorithm).

- `up_pred`: where *we think* "up" is, in the board's own axes. (`quat_conj` is the inverse rotation: world → body.)
- `up_meas`: where the accelerometer says up is (a unit arrow).
- `v3_cross(up_meas, up_pred)`: the two arrows disagree by some angle; their cross product is an axis (and a size proportional to the disagreement) that turns the prediction toward the measurement.
- We **add** this to the gyro rate, scaled by `kp`. So if the estimate has drifted off, we effectively "spin" it slightly toward gravity. A bigger `kp` means trusting the accelerometer more. (The sign is verified by the unit test `test_gravity_pulls_tilt_to_truth`.)

```c
Vec3 wb = v3_sub(w, imu->bias);
if (v3_norm(wb) < DEG2RAD(1.0) && fabs(an - GRAVITY) < 0.3)    /* looks perfectly still: refine the bias */
    imu->bias = v3_add(imu->bias, v3_scale(wb, 0.002));
```

**Bias tracking.** If the board looks perfectly still (tiny rotation rate, gravity reading very close to 1 g), then whatever the gyro still reads *is* bias. Nudge the bias estimate 0.2 % toward it. This slowly cancels bias changes caused by temperature.

```c
imu->rot = quat_normalize(quat_mul(imu->rot, quat_from_rotvec(v3_scale(wc, dt))));
push_history(imu, t);
```

**The integration step.** `wc × dt` is a tiny rotation vector (rate × time = angle, pointing along the spin axis). `quat_from_rotvec` makes it a quaternion, and `quat_mul` **composes** it with the current orientation. We multiply on the *right* because the gyro measures rate in the *body's own* axes. `quat_normalize` rescales the quaternion to length exactly 1: tiny rounding errors would otherwise accumulate over millions of multiplications and the "rotation" would slowly stop being one. Then we store the new estimate.

> **C lesson: reading nested function calls.**
>
> `imu->rot = quat_normalize(quat_mul(imu->rot, quat_from_rotvec(v3_scale(wc, dt))));` looks dense but evaluates from the **inside out**, each result feeding the next call: `v3_scale` → `quat_from_rotvec` → `quat_mul` → `quat_normalize`. Each function takes and returns a small struct *by value*, so there are no pointers to worry about, and the data flows like a pipeline. If a line like this is hard to read, split it into four statements with named temporaries; the compiler generates the same code.


## `init_step` (lines 45–62): start-up calibration

```c
if (RAD2DEG(v3_norm(w)) > 15.0) { /* being moved: restart the still-window */
    imu->init_count = 0;
    imu->init_sum_a = imu->init_sum_w = v3(0, 0, 0);
    return;
}
imu->init_sum_a = v3_add(imu->init_sum_a, a);
imu->init_sum_w = v3_add(imu->init_sum_w, w);
if (++imu->init_count < imu->init_samples) return;
```

Collect 100 samples (1 s at 100 Hz) **as long as the board is not moving** (rotation rate under 15°/s). If you move it, throw everything away and start again. Instead of storing all 100 samples (the Python version kept a list), we keep a **running sum** and a count: the average only needs the total, so memory use is constant. `++imu->init_count` increments first, then compares.

> **C lesson: `++x` versus `x++`.**
>
> Both add one. The difference is the value of the expression: `x++` gives the **old** value, `++x` gives the **new** one.
>
> ```csnip
> int a = 5, b = 5;
> int old = a++;      /* old = 5, a = 6 */
> int now = ++b;      /* now = 6, b = 6 */
> ```
>
> So `if (++imu->init_count < imu->init_samples) return;` adds one to the count and *then* compares the new count with 100: after the hundredth sample it falls through to finish calibration.


```c
Vec3 a_mean = v3_scale(imu->init_sum_a, 1.0 / imu->init_count);
imu->bias = v3_scale(imu->init_sum_w, 1.0 / imu->init_count);   /* still => whatever the gyro reads IS the bias */
imu->rot = quat_taking(v3_scale(a_mean, 1.0 / v3_norm(a_mean)), v3(0, 0, 1));
```

Average out the noise:

- The average gyro reading while stationary **is** the bias.
- The average accelerometer direction is where "up" is, so the smallest rotation that takes that arrow to world +z (`quat_taking`, doc 04) is the initial orientation. It picks yaw = 0 arbitrarily; there is no way to know it.

```c
imu->last_t = t;
imu->has_last = 1;
imu->ready = 1;
push_history(imu, t);
```

Calibration done; the history now starts here.

## `push_history` (lines 32–42)

```c
imu->hist_t[imu->hist_n] = t;
imu->hist_q[imu->hist_n] = imu->rot;
imu->hist_n++;
if (imu->hist_n > imu->history_cap) {
    size_t keep = imu->hist_n - HISTORY_TRIM;
    memmove(imu->hist_t, imu->hist_t + HISTORY_TRIM, keep * sizeof(double));
    memmove(imu->hist_q, imu->hist_q + HISTORY_TRIM, keep * sizeof(Quat));
    imu->hist_n = keep;
}
```

Store the estimate (as a quaternion: 4 numbers, compact). The history is capped at 12,000 entries (about 2 minutes at 100 Hz); when it overflows we discard the oldest 1,000 by sliding everything else down with `memmove` (a copy that is safe even when the source and destination overlap, unlike `memcpy`). That keeps memory bounded: the same idea as a ring buffer, done in bulk because shifting the array for every single sample would waste time.

> **C lesson: `memmove`, and the unsigned subtraction trap.**
>
> `memcpy(dest, src, bytes)` copies bytes but is **not allowed** when the two regions overlap. Sliding an array down by 1,000 entries makes them overlap, so we use **`memmove`**, which handles overlap correctly.
>
> A related trap is that `hist_n` and `HISTORY_TRIM` are *unsigned* (`size_t`). Unsigned subtraction cannot go below zero; it **wraps around** to an enormous number:
>
> ```c
> /* ex24_unsigned.c */
> #include <stdio.h>
> #include <stddef.h>
>
> int main(void)
> {
>     size_t a = 3, b = 5;
>     printf("3 - 5 as size_t is %s\n", (a - b) > 1000000 ? "a huge number" : "-2");
>
>     /* "for (size_t i = n - 1; i >= 0; i--)" NEVER ends: an unsigned i is always >= 0.
>        To count down safely, test before decrementing: */
>     int data[3] = {10, 20, 30};
>     for (size_t i = 3; i-- > 0; ) printf("%d%c", data[i], i ? ' ' : '\n');
>     return 0;
> }
> ```
>
> ```text
> 3 - 5 as size_t is a huge number
> 30 20 10
> ```
>
> The history code is safe because it only subtracts after checking `hist_n > history_cap`, which is larger than the trim. When you write `a - b` with unsigned types, ask yourself whether `b` can ever be bigger than `a`.


## `imu_rotation_at` (lines 92–106): "which way were we facing at time t?"

```c
if (t <= imu->hist_t[0]) return imu->hist_q[0];       /* clamp: never extrapolate */
if (t >= imu->hist_t[n - 1]) return imu->hist_q[n - 1];
```

If the question is outside the time range we have, answer with the nearest end instead of guessing.

```c
size_t lo = 0, hi = n - 1;
while (hi - lo > 1) {
    size_t mid = lo + (hi - lo) / 2;
    if (imu->hist_t[mid] <= t) lo = mid; else hi = mid;
}
```

The history is sorted by time, so we use **binary search**: look at the middle entry; if it is at or before `t`, the answer is in the upper half, otherwise the lower half; repeat. Each step halves the range, so even 12,000 entries need only about 14 steps (versus 12,000 for a linear scan). When the loop ends, `hist_t[lo] <= t < hist_t[hi]` with `hi = lo + 1`.

> **C lesson: a complete binary search you can run.**
>
> ```c
> /* ex25_bracket.c */
> #include <stdio.h>
> #include <stddef.h>
>
> /* Find lo such that hist_t[lo] <= t < hist_t[lo + 1]; t must lie inside the range. */
> static size_t bracket(const double *hist_t, size_t n, double t)
> {
>     size_t lo = 0, hi = n - 1;
>     while (hi - lo > 1) {
>         size_t mid = lo + (hi - lo) / 2;
>         if (hist_t[mid] <= t) lo = mid; else hi = mid;
>     }
>     return lo;
> }
>
> int main(void)
> {
>     double times[6] = {0.00, 0.01, 0.02, 0.03, 0.04, 0.05};
>     double t = 0.034;
>     size_t lo = bracket(times, 6, t);
>     double frac = (t - times[lo]) / (times[lo + 1] - times[lo]);
>     printf("t=%.3f lies between samples %zu (%.2f) and %zu (%.2f), %.0f%% of the way\n",
>            t, lo, times[lo], lo + 1, times[lo + 1], frac * 100.0);
>     return 0;
> }
> ```
>
> ```text
> t=0.034 lies between samples 3 (0.03) and 4 (0.04), 40% of the way
> ```
>
> The loop keeps `lo` at a time that is `<= t` and `hi` at one that is `>`, and halves the gap until they are neighbours. `%%` in the format string prints a literal `%`. The `frac` you compute at the end is what `imu_rotation_at` hands to Slerp.


```c
double frac = (t - imu->hist_t[lo]) / (imu->hist_t[lo + 1] - imu->hist_t[lo]);
return quat_slerp(imu->hist_q[lo], imu->hist_q[lo + 1], frac);
```

The IMU samples are 10 ms apart but we are asked about times in between. `frac` says how far between the two samples `t` falls (0 = at the first, 1 = at the second), and **Slerp** (doc 04) interpolates the orientation: the shortest rotation arc at constant angular speed.

The mapper calls this once per *point* when it deskews a scan (about 150,000 times per scan), which is why it is a binary search and not a scan through the array.

---

## What to take from this file

1. **Integrating a sensor accumulates its errors** (drift). You always need a second, absolute reference.
2. **Calibrate at start-up** when you know the true answer (stationary = zero rotation, gravity = up).
3. **Store timestamped history** so other parts of the system can look up the state at any past instant. This is how a fast sensor serves a slower, bigger measurement (a LiDAR scan lasting 0.5 s).
4. **Allocate once, bound your memory.** The filter never calls `malloc` while running; its history is a fixed-size array that discards its oldest entries.
