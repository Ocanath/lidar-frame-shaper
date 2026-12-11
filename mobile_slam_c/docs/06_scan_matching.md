# 06: Finding where you are (`icp.c` and `mapper.c`)

This is the hardest part of the project. Take it slowly; the maths is a few simple ideas stacked.

> **C lessons in this file.** The maths is the hard part; the C is mostly things you already know, used at a bigger scale: arrays inside structs, out-parameters, nested loops with `break` and `continue`, returning a struct of results, and above all **who owns each block of memory**. Chapter 02 section 4 (heap and ownership) is the one to have fresh.


---

# Part A: `icp.h` and `icp.c`

## The idea of ICP

You have a **map** (points you collected earlier) and a **new scan** from a slightly different spot. You do not know exactly how far you moved. Guess a movement, apply it to the scan, and see how well the scan lands on the map. Then nudge the guess to land better. Repeat until it stops improving. That is **Iterative Closest Point**:

1. Move the scan by the current guess.
2. For each scan point, find the **closest map point** (a *correspondence*).
3. Compute the movement that makes those pairs closer.
4. Go to 1.

## "Point-to-plane": a better way to measure "closer"

Measuring point-to-point distance has a problem: a flat wall looks the same however you slide along it, but point-to-point ICP wastes effort trying to match individual points. **Point-to-plane** says: only the distance *away from the surface* matters; sliding along the surface costs nothing, which is physically right. For a scan point `p`, its matched map point `q` and the map surface's normal `n`:

```
residual  r = n · (p − q)          (a signed distance off the wall, in metres)
```

We want to choose the pose that makes all the `r`s as small as possible. That is a **least-squares** problem: minimise the sum of `r²`.

## Linearising: turning it into a matrix equation

If we move by a *small* amount (a small rotation `ω` and a small translation `t`) the residual changes approximately **linearly**:

```
r_new ≈ r + J · δ          δ = [ω_x ω_y ω_z  t_x t_y t_z]    (6 unknowns)
```

`J` is a row of 6 numbers per correspondence (the **Jacobian**: how much `r` changes per unit of each unknown). Minimising `Σ (r + Jδ)²` over δ has a closed-form answer, the **normal equations**:

```
(JᵀJ) δ = −Jᵀ r        i.e.   A δ = b
```

`A` is a 6×6 matrix and `b` a 6-vector. Solving that one small system gives the best nudge. Very fast, even with thousands of points.

## The parameters and the target (`icp.h`)

```c
typedef struct {
    double corr_schedule[ICP_MAX_STAGES]; /* max correspondence distance per stage (m) */
    int n_stages;
    int iters_per_stage;
    double sigma_d;     /* point-to-plane noise (m) */
    double sigma_r;     /* trust in the IMU rotation (rad) */
    double sigma_t;     /* trust in the constant-velocity translation (m) */
    double huber_k;     /* residual (m) beyond which weights fall off as 1/|r| */
} IcpParams;
```

`icp_params_default` (lines 6–17) fills in: `corr_schedule = {0.6, 0.3, 0.15}` over 3 stages, `iters_per_stage = 8`, `sigma_d = 0.05`, `sigma_r = 0.5°` (in radians), `sigma_t = 0.3`, `huber_k = 0.10`. (A fixed array with a stage count replaces the Python tuple.)

> **C lesson: fixed-size arrays in a struct, and a "default" function.**
>
> `double corr_schedule[ICP_MAX_STAGES]` is an array whose size is a named constant (`#define ICP_MAX_STAGES 4`) so the number is written once; `n_stages` says how many of the four slots are in use. Arrays in C have a fixed size, so "an array that may be shorter" is always an array **plus a count**.
>
> `icp_params_default(IcpParams *p)` fills in a struct that the caller supplies (an output parameter, chapter 02) with sensible values. Callers start from the defaults and change only what they need, so adding a new setting later cannot leave an old caller with an uninitialised field: the default function sets it. `mapper_config_default` and `pipeline_config_default` follow the same pattern.


- **`corr_schedule`**: "coarse to fine". First accept matches up to 0.6 m apart (so a big initial error can still find its way), then 0.3 m, then 0.15 m (tight, precise).
- **`iters_per_stage`**: 8 iterations at each of those three stages.
- **`sigma_d`**: how noisy a distance measurement is (5 cm). A **sigma** is a standard deviation, and weighting by `1/σ²` is how you combine information from sources of different reliability.
- **`sigma_r`, `sigma_t`**: how much we trust the *prediction* (explained below).
- **`huber_k`**: residual size (10 cm) above which a point is treated as a likely outlier.

```c
typedef struct {
    PointCloud pts;
    Vec3 *normals;
    KdTree tree;
    int valid;
} Target;
```

`Target` is what we register against: the map points, one **surface normal** for each, and a **KD-tree** over the points (doc 04) for fast nearest-neighbour lookups. Building the tree and the normals costs something, so the mapper does it once per few scans, not once per scan.

> **C lesson: a struct that owns memory.**
>
> `Target` contains a `PointCloud` (which owns an array), a pointer `normals` to another heap array, and a `KdTree` (which owns two more). It is **one object with four allocations**, and the pair `target_build` / `target_free` is what creates and releases all of them together. The `valid` field says whether the object currently holds something. This is the pattern from doc 05, scaled up: *if a struct allocates, it needs a matching free function, and its owner must call it exactly once.*


## Surface normals: `estimate_normal` (lines 30–52)

Open3D used to do this for us. The idea: around any point on a wall, the neighbouring points lie in a flat sheet. The direction in which they vary **least** is the normal.

```c
int cnt = kd_knn_radius(tree, pts[i], radius, max_nn, nn_idx, nn_d2);
if (cnt < 3) return v3(0, 0, 1); /* too few neighbours to define a plane */
```

Ask the KD-tree for up to 30 neighbours within 45 cm (`radius = 3 × voxel size`). Fewer than 3 points cannot define a plane; use "up" as a harmless default.

```c
Vec3 mean = v3(0, 0, 0);
for (int k = 0; k < cnt; k++) mean = v3_add(mean, pts[nn_idx[k]]);
mean = v3_scale(mean, 1.0 / cnt);

double c[6] = {0, 0, 0, 0, 0, 0}; /* xx xy xz yy yz zz */
for (int k = 0; k < cnt; k++) {
    Vec3 d = v3_sub(pts[nn_idx[k]], mean);
    c[0] += d.x * d.x; c[1] += d.x * d.y; c[2] += d.x * d.z;
    c[3] += d.y * d.y; c[4] += d.y * d.z; c[5] += d.z * d.z;
}
```

Find the neighbours' centre (the mean), then build their **covariance matrix**: a 3×3 symmetric table whose entries say how much the neighbours spread in each pair of directions (`Σ dx·dx`, `Σ dx·dy`, ...). Only 6 numbers are needed because it is symmetric.

```c
Mat3 S = {{c[0], c[1], c[2], c[1], c[3], c[4], c[2], c[4], c[5]}};
double ev[3];
Mat3 V;
sym3_eigen(&S, ev, &V);
return v3(V.m[0], V.m[3], V.m[6]); /* column 0 = eigenvector of the smallest eigenvalue */
```

The **eigenvectors** of the covariance matrix are the principal directions of the point sheet; the eigenvalues say how much spread there is along each. A flat sheet has two large eigenvalues (the two directions along the sheet) and one tiny one (across it). So the eigenvector with the *smallest* eigenvalue, column 0 from `sym3_eigen` (doc 04), is the surface normal. Its sign (in or out of the wall) is arbitrary, and that is fine: the point-to-plane residual just flips sign, and the squared error does not care.

> **C lesson: out-parameters with arrays and structs.**
>
> `sym3_eigen(&S, ev, &V)` returns two things through pointers. `&S` and `&V` are the addresses of two `Mat3` variables (`const Mat3 *S` is read-only input, `Mat3 *evecs` is output). `ev` is a `double ev[3]` array; an array name becomes a pointer to its first element on its own, so no `&` is needed. The result is read back with `V.m[0]`, `V.m[3]`, `V.m[6]`: the first column of a row-major 3×3 matrix (`m[3*row + col]` with `col = 0`).


`target_build` (lines 54–69) takes ownership of a `PointCloud`, allocates the `normals` array, builds the tree, and calls `estimate_normal` for every point.

## `icp_register` (lines 72–153), step by step

```c
Mat3 R_pred = T_pred.R;
Vec3 t_pred = T_pred.t;
Mat3 R = R_pred;
Vec3 t = t_pred;
const double w_d = 1.0 / (prm->sigma_d * prm->sigma_d);
```

Unpack the **predicted** pose (from IMU rotation + constant velocity). The current estimate `R, t` starts equal to the prediction. `w_d` is the data weight `1/σ²`. (`Pose` is passed *by value*, so `R` and `t` are our own copies and the caller's prediction is untouched.)

> **C lesson: `const` locals and by-value structs.**
>
> `const double w_d = 1.0 / (...)` declares a local that must not change after it is set. It costs nothing, and the compiler will stop you from assigning to it by accident. `Pose T_pred` is passed **by value** (a copy of 96 bytes), so `R` and `t` below are copies the function may modify freely while the caller's prediction stays intact. Compare with `const IcpParams *prm`, a large struct that is only read, so it is passed by pointer.


```c
for (int stage = 0; stage < prm->n_stages; stage++) {
    md = prm->corr_schedule[stage];
    for (int iter = 0; iter < prm->iters_per_stage; iter++) {
        double A[36] = {0}, b[6] = {0};
        size_t n_ok = 0;
```

Outer loop over the correspondence distances, inner loop over iterations. `A` (6×6, stored flat) and `b` start at zero; `= {0}` zero-fills the whole array.

> **C lesson: `break` and `continue` in nested loops.**
>
> This function has three nested loops: `stage` (outer), `iter` (middle), and the loop over points (inner). Each jump statement affects **only the loop it is directly inside**:
>
> | Statement | Where | Effect |
> |---|---|---|
> | `if (j < 0) continue;` | in the point loop | skip this point, go to the next point |
> | `if (n_ok < 30) break;` | in the `iter` loop | stop iterating at this stage; the `stage` loop moves on to the next, tighter stage |
> | `if (!lin_solve(A, b, 6)) break;` | in the `iter` loop | same: give up on this stage |
> | `if (... converged) break;` | in the `iter` loop | the stage has converged; next stage |
>
> C has no "break out of two loops" statement; if you need one you set a flag or use `goto`. Also notice `double A[36] = {0}, b[6] = {0};` at the top of each iteration: **local arrays are not zeroed automatically**, so `= {0}` is what makes the accumulation (`+=`) start from zero every time.


```c
for (size_t i = 0; i < n_src; i++) {
    Vec3 pw = v3_add(mat3_apply(&R, src[i]), t);       /* source point in map coordinates */
    double d2;
    int j = kd_nearest(&tgt->tree, pw, md, &d2);       /* closest map point */
    if (j < 0) continue;
    n_ok++;
```

For every scan point: move it into the map frame using the *current* pose estimate, then ask the KD-tree for the nearest map point **within `md`**. If nothing is that close, `j` is −1 and we skip it.

```c
Vec3 n_w = tgt->normals[j];
double r = v3_dot(n_w, v3_sub(pw, tgt->pts.p[j])); /* signed distance to the map's tangent plane */
Vec3 n_b = mat3_apply_t(&R, n_w);                  /* the normal expressed in the scan's frame */
double ar = fabs(r);
double w = (ar < prm->huber_k ? 1.0 : prm->huber_k / ar) * w_d; /* Huber weight x 1/sigma^2 */
```

For the matched pair: the map surface normal `n_w` and the point-to-plane residual `r = n · (p − q)`.

- `n_b` is the normal re-expressed in the **base** frame (`Rᵀ n`; `mat3_apply_t` multiplies by the transpose, which for a rotation is the inverse). The perturbation `δ` is defined in the scanner's own frame, so the Jacobian needs normals in that frame too.
- `w` is the **Huber weight**: residuals under 10 cm get weight 1; larger ones get `0.1/|r|`, so far-off pairs (a person walking past, a bad match) pull on the answer less and less instead of dominating it. This is "robust" estimation. It is multiplied by `w_d` to include the `1/σ²`.

```c
Vec3 c = v3_cross(src[i], n_b);                    /* d r / d(rotation) */
double J[6] = {c.x, c.y, c.z, n_b.x, n_b.y, n_b.z}; /* d r / d(translation) = n_b */
for (int a = 0; a < 6; a++) {                      /* A += w J J^T ;  b -= w J r */
    double wj = w * J[a];
    for (int k = a; k < 6; k++) A[6 * a + k] += wj * J[k];
    b[a] -= wj * r;
}
```

**Building the normal equations.** One row `J` per correspondence, 6 numbers:

- the last three (`n_b`) say "moving the scanner along `n_b` changes the residual one-for-one";
- the first three (`p_b × n_b`) say how a *rotation* changes the residual (a rotation moves a far-away point further, so the effect scales with the point's position).

(Derivation, in case you like it: move the point to `p + R(ω × p_b) + R t_b`. Then `Δr = nᵀR(ω × p_b + t_b) = n_b·(ω × p_b) + n_b·t_b = (p_b × n_b)·ω + n_b·t_b`.)

The Python version built a giant matrix of all the `J` rows and multiplied. In C we never store `J`: each correspondence adds its own small contribution `w·J·Jᵀ` to `A` and `−w·J·r` to `b` as we go, then discards its row. Memory use stays constant however many points there are. `A` is symmetric, so we only fill the upper triangle (`k >= a`) and copy it across afterwards:

```c
if (n_ok < 30) break; /* too little overlap at this distance: go on to the next stage */
for (int a = 0; a < 6; a++)                            /* mirror the upper triangle */
    for (int k = 0; k < a; k++) A[6 * a + k] = A[6 * k + a];
```

With fewer than 30 matches there is not enough to work with, so stop this stage (`break` leaves only the inner loop; the next, tighter stage still runs).

### The key idea: priors

```c
Mat3 Rrel = mat3_mul(mat3_transpose(R_pred), R);
Vec3 omega_cur = mat3_to_rotvec(Rrel);
Vec3 t_err = mat3_apply_t(&R, v3_sub(t, t_pred));
for (int a = 0; a < 3; a++) {
    A[6 * a + a] += inv_sr2;
    A[6 * (a + 3) + (a + 3)] += inv_st2;
}
b[0] -= omega_cur.x * inv_sr2; b[1] -= omega_cur.y * inv_sr2; b[2] -= omega_cur.z * inv_sr2;
b[3] -= t_err.x * inv_st2;     b[4] -= t_err.y * inv_st2;     b[5] -= t_err.z * inv_st2;
```

**Why this exists.** Your scanner draws a vertical slice. In a single slice, nothing constrains movement *perpendicular to that slice*; plain ICP can slide that way and report a wildly wrong answer with a perfect-looking fit (I saw exactly this: a 21° rotation "correction" in an early test run).

The fix is to add **prior information**: extra terms in the least-squares problem that say "unless the data strongly disagrees, stay close to the prediction":

```
cost  =  Σ r²/σ_d²   (LiDAR data)
      +  |rotation − predicted rotation|² / σ_r²    (the IMU says 0.5° accuracy)
      +  |translation − predicted translation|² / σ_t²   (constant velocity, ~0.3 m)
```

`omega_cur` is "how far the current estimate has already moved from the predicted rotation", as a rotation vector. Each extra term just adds to the diagonal of `A` (the first three diagonal entries for rotation, the last three for translation) and to `b`. Where the LiDAR data pins something down, its contribution to `A` is huge (thousands of points × 1/0.0025) and swamps the prior. Where the data cannot see (the unconstrained direction) the data adds nothing, so the prior decides and the answer stays at the prediction. A beautiful property: no special cases or "degeneracy detectors" are needed; the maths blends them automatically.

```c
if (!lin_solve(A, b, 6)) break;
Vec3 d_rot = v3(b[0], b[1], b[2]), d_trans = v3(b[3], b[4], b[5]);

t = v3_add(t, mat3_apply(&R, d_trans));                /* update uses the OLD R */
R = mat3_mul(R, mat3_from_rotvec(d_rot));
if (v3_norm(d_trans) < 1e-4 && v3_norm(d_rot) < 1e-5) break; /* converged */
```

Solve the 6×6 system (`lin_solve`, doc 04; the answer overwrites `b`), then apply the nudge: translation in the body frame is rotated into the map frame by `R` before adding; the rotation is composed on the right (body-frame update). Note `t` is updated **before** `R`, using the old `R`. Stop early once the nudge is under 0.1 mm and 0.00001 rad: converged.

### The result (lines 134–153)

After all stages, recompute matches at the tightest distance and report:

- `n_inliers`: how many scan points found a neighbour within 15 cm,
- `fraction`: that as a fraction of the scan,
- `rmse`: the typical leftover error (root mean square) of those inliers.

```c
res.rmse = n_in ? sqrt(sum_r2 / (double)n_in) : INFINITY;
```

The mapper uses these three numbers to decide whether to trust the result. (If nothing matched at all the error is reported as infinity, which fails every check.)

> **C lesson: returning several results as a struct.**
>
> `icp_register` returns an `IcpResult`, a struct holding the pose `T`, `n_inliers`, `fraction` and `rmse`. For a handful of related results this is clearer than a row of output parameters, and it is cheap because the struct is small. `INFINITY` is a constant from `<math.h>`; `n_in ? ... : INFINITY` ("if there were any inliers, the RMS, otherwise infinity") uses the fact that a non-zero integer counts as true.


---

# Part B: `mapper.h` and `mapper.c`

## `Scan` and `ScanAssembler`

```c
typedef struct {
    Vec3 *pts;          /* n points, base frame, raw (not deskewed) */
    double *times;      /* n timestamps, local-clock seconds */
    double *motor;      /* n motor angles (rad) */
    size_t n;
    double rx_s;        /* local time the last contributing packet arrived */
    double t_start, t_end;
} Scan;
```

A "scan" is a **chunk of 0.5 s of points** already in the base frame, with a timestamp per point, the Pi time the last packet arrived, and the motor angle per point. The three arrays are `malloc`'d, so a `Scan` **owns** them and must be released with `scan_free`. `scan_t_ref` returns the midpoint in time; we will express the whole chunk "as seen from the scanner at `t_ref`".

`scan_assembler_add` (lines 32–76) collects points packet by packet:

```c
if (a->n + n > a->cap) { /* grow the three parallel arrays together */
    ...
    a->pts = (Vec3 *)xrealloc(a->pts, cap * sizeof(Vec3));
    ...
}
memcpy(a->pts + a->n, pts, n * sizeof(Vec3));
...
if (tmax - a->t0 < a->period) return 0; /* not a full scan yet */
```

Each packet's points are **appended** to growing arrays (`memcpy` copies the bytes). When the newest point is 0.5 s or more after the first one, the scan is complete.

```c
out->pts = a->pts;
out->times = a->t;
out->motor = a->m;
out->n = a->n;
...
a->pts = NULL;
a->t = a->m = NULL;
a->n = a->cap = 0;
```

Here is a classic C **ownership hand-over**: instead of copying 150,000 points, the assembler gives its three buffers to the caller's `Scan` (`out`), then sets its own pointers to `NULL` so it will allocate fresh ones next time. No copy, no leak, no double free. `hint` remembers the previous scan's size so the next allocation is about the right size from the start.

> **C lesson: handing over a heap block, run it yourself.**
>
> ```c
> /* ex26_ownership.c */
> #include <stdio.h>
> #include <stdlib.h>
>
> typedef struct { double *pts; size_t n; } Scan;                 /* a Scan OWNS pts       */
> typedef struct { double *pts; size_t n, cap; } Assembler;       /* so does the Assembler, until hand-over */
>
> static void scan_free(Scan *s) { free(s->pts); s->pts = NULL; s->n = 0; }
>
> static void hand_over(Assembler *a, Scan *out)
> {
>     out->pts = a->pts;                  /* the Scan now owns the block: no copy */
>     out->n = a->n;
>     a->pts = NULL;                      /* the Assembler gives it up ...         */
>     a->n = a->cap = 0;                  /* ... and starts again empty            */
> }
>
> int main(void)
> {
>     Assembler as = {0};
>     as.cap = 4;
>     as.pts = (double *)malloc(as.cap * sizeof(double));
>     if (!as.pts) return 1;
>     for (size_t i = 0; i < 3; i++) as.pts[as.n++] = i * 0.5;
>
>     Scan scan = {0};
>     hand_over(&as, &scan);
>     printf("scan owns %zu points; assembler holds %s\n", scan.n, as.pts ? "a block" : "nothing");
>     printf("scan.pts[2] = %g\n", scan.pts[2]);
>
>     scan_free(&scan);
>     scan_free(&scan);                   /* a second free is harmless: free(NULL) does nothing */
>     free(as.pts);                       /* also harmless: it is NULL */
>     printf("done: no leak and no double free\n");
>     return 0;
> }
> ```
>
> ```text
> scan owns 3 points; assembler holds nothing
> scan.pts[2] = 1
> done: no leak and no double free
> ```
>
> `a->n = a->cap = 0;` is an *assignment chain*: it evaluates right to left, so both fields become zero. After the hand-over there is exactly **one** pointer to the block that counts, and exactly one place that will free it. That is the whole discipline of ownership.


## `MapperConfig`

A bundle of tuning numbers, each commented in `mapper.h`, with defaults set in `mapper_config_default` (lines 78–99). Worth knowing:

- `voxel_icp = 0.15`: scans are thinned to one point per 15 cm cube before ICP. Fewer points = faster, and it evens out density.
- `min_range = 0.8`: ignore returns closer than 0.8 m (the scanner's own body).
- `max_jump_m`, `max_jump_deg`: how far ICP is allowed to move the pose away from the prediction before we call it suspicious.
- `init_coverage`, `init_bins`, `init_sigma_t`: the start-up phase (below).

## The `Mapper` struct

State the mapper remembers between scans: `T` the current pose, `v` velocity estimate, `t_prev` the previous scan time, `R_imu_prev` the IMU orientation at that time, `map` (a `VoxelGrid` holding the whole map, doc 04), `traj` (a growable array of `TrajEntry`: time, pose, accepted?), `lost_streak`, `cov` (one flag per motor-angle bin seen, with a count) and `target` (the current ICP target).

`mapper_init_coverage` and `mapper_initialized` (lines 119–120) report how much of the motor sweep has been seen, and whether it is enough.

## `mapper_process` (lines 175–313): the main routine, step by step

**Lines 179–198: clean up the input.**

```c
double r = v3_norm(scan->pts[i]);
if (r > cfg->min_range && r < cfg->max_range) {
    pts[np] = scan->pts[i];
    times[np] = scan->times[i];
    motor[np] = scan->motor[i];
    np++;
}
```

Distance of each point from the scanner; copy only the points that are not too close (the scanner's own body) or too far. Then, if fewer than 200 points survive (line 194), give up on this scan, free the temporary arrays, and return the old pose with `ok = 0`.

> **C lesson: filtering an array with a second index.**
>
> `np` counts how many points have been kept. The loop reads from position `i` but writes to position `np`, which only advances when a point passes the test: `if (keep) { out[np] = in[i]; np++; }`. The arrays are compacted without any removal function, and afterwards `np` is the new length. It is the C equivalent of a Python list comprehension with an `if`, and it uses constant memory.


**Lines 200–201.**

```c
Quat R_imu_ref = use_imu ? imu_rotation_at(imu, t_ref) : quat_identity();
```

Ask the IMU history "which way were we facing at the scan's mid-time?" (`imu` may be `NULL` for LiDAR-only mode: pointers can be tested for `NULL`.)

**Lines 203–217: Step 1, predict the new pose.**

```c
const int first = !m->has_prev;
```

Is this the very first scan?

- **First scan:** the pose is the identity, except the rotation is set from the IMU (line 208) so the map's **z axis is "up"** from the start. The map's origin is "where the scanner was at scan 1".
- **Later scans:**
  - `d_rot = conj(R_imu_prev) * R_imu_ref` = how much the IMU says we **rotated** since the last scan (relative rotation, which is accurate even if the IMU's absolute yaw has drifted).
  - New rotation = old pose rotation × that.
  - New position = old position + `velocity × dt` ("constant velocity" assumption), with `dt` clamped between 0 and 1 s (`dt_c`) so a long gap cannot throw the guess far.

This is a **motion model**: use physics to guess before looking at the data.

**Lines 219–230: Step 2, deskew and thin.**

```c
Vec3 *pts_d = (Vec3 *)xmalloc(np * sizeof(Vec3));
if (use_imu && cfg->deskew) deskew(pts_d, pts, times, np, t_ref, imu, &T_pred, m->v, first);
else memcpy(pts_d, pts, np * sizeof(Vec3));
```

Deskew (explained below), then thin to one point per 15 cm cube for ICP with a temporary `VoxelGrid` (lines 224–230).

**Lines 232–257: Steps 3 and 4, register and sanity-check.**

```c
if (!first) {
    maybe_refresh_target(m, T_pred.t);
```

The first scan has nothing to be matched against. Otherwise make sure the ICP target (the local map) is fresh.

```c
IcpParams prm = cfg->icp;
if (initializing) prm.sigma_t = cfg->init_sigma_t;
IcpResult res = icp_register(src.p, src.n, &m->target, T_pred, &prm);
```

Run ICP. `prm` is a *copy* of the settings (structs are copied on assignment), so changing `sigma_t` here does not alter the configuration. While **initializing**, use a tiny translation uncertainty (2 cm), which effectively pins the position still (see "Start-up phase").

```c
Vec3 d_t = mat3_apply_t(&T_pred.R, v3_sub(res.T.t, T_pred.t));
Mat3 d_R = mat3_mul(mat3_transpose(T_pred.R), res.T.R);
double jump_m = v3_norm(d_t);
double jump_deg = RAD2DEG(quat_angle(quat_from_mat3(d_R)));
```

`d_t` and `d_R` are "how far did ICP move the pose away from my prediction". Its translation length is `jump_m`; its rotation size is `jump_deg` (`quat_angle` is the angle of the rotation).

```c
int good_fit = (res.n_inliers >= (size_t)cfg->min_inliers && fitness >= cfg->min_fitness &&
                rmse <= cfg->max_rmse);
ok = ((good_fit || initializing) && jump_m <= cfg->max_jump_m && jump_deg <= cfg->max_jump_deg);
if (ok) T_new = res.T;
```

Accept the ICP answer only if: enough points matched, the matches are tight (low RMS), **and** it did not jump absurdly far from the prediction. (During initialization the fit check is waived, because the pose is pinned anyway and we need the map to keep growing.) If any test fails, `T_new` stays as the **prediction** and the scan is marked rejected. This guards against one bad match corrupting the whole map.

**Lines 259–260: Step 5, tilt correction.**

```c
if (ok && use_imu && !first) T_new = tilt_correct(m, T_new, R_imu_ref);
```

See below.

**Lines 262–277: update the velocity.**

```c
Vec3 v_new = v3_scale(v3_sub(T_new.t, m->T.t), 1.0 / dt);
m->v = v3_add(v3_scale(m->v, 0.5), v3_scale(v_new, 0.5)); /* smooth the velocity estimate */
```

Velocity = distance moved ÷ time, mixed 50/50 with the old estimate to smooth noise. While initializing, velocity is forced to zero. If the scan was rejected, velocity decays by 10 % (`m->v = v3_scale(m->v, 0.9)`) rather than carrying on indefinitely.

**Lines 279–292:** store the new pose, time, and a trajectory entry (the `traj` array doubles in size when full, like `pc_push`).

**Lines 294–302: add to the map and record coverage.**

```c
add_to_map(m, pts_d, np);
...
double frac = pymod(motor[i], SLAM_PI) / SLAM_PI;
int bin = (int)(frac * cfg->init_bins) % cfg->init_bins;
if (!m->cov[bin]) { m->cov[bin] = 1; m->cov_count++; }
```

Only accepted scans go into the map (so rejected ones cannot pollute it). Then record which motor angles we have now seen: a vertical plane at motor angle θ is the same plane as at θ + 180°, so we take the angle **modulo π** and divide the half-turn into 36 bins (5° each). `cov` has one flag per bin and `cov_count` counts the flags set. Once 90 % are covered (at least 33 of the 36 bins, since 32 is only 88.9 %), `mapper_initialized` becomes true.

**Lines 304–312:** fill in the result for the caller and **free every temporary array** this call allocated (`pts`, `times`, `motor`, `pts_d`, and the `src` cloud). Every `xmalloc` in a function either ends in a `free` here or is handed to a longer-lived owner. This is the discipline that keeps a program running for hours without leaking memory. (The early `return` at line 197 frees the three arrays that exist at that point.)

> **C lesson: cleanup discipline, and `goto cleanup`.**
>
> A function that allocates several temporary blocks has several places it can return early. Missing a `free` on just one path leaks memory every time that path is taken, which in a program that runs for hours means running out of RAM. This project frees at every return by hand, but a common C idiom is a single exit:
>
> ```c
> /* sketch: a common pattern for several allocations */
> int process(size_t n)
> {
>     int ok = 0;
>     double *a = malloc(n * sizeof *a);
>     double *b = malloc(n * sizeof *b);
>     if (!a || !b) goto cleanup;     /* jump to the one place that frees everything */
>     /* ... use a and b ... */
>     ok = 1;
> cleanup:
>     free(a);                        /* free(NULL) is allowed, so a failed allocation is fine */
>     free(b);
>     return ok;
> }
> ```
>
> `goto` has a bad reputation from spaghetti code, but this one use (forward jump to a cleanup label) is how the Linux kernel and many embedded programs handle errors. Whichever style you choose, the rule is the same: **every path out of the function must release everything the function still owns.**


---

## `deskew`: correcting for motion during a scan (lines 160–169)

A scan takes 0.5 s. During that time you may have turned or walked, so the first point and the last point were measured from **different** poses. If you ignore that, flat walls come out curved or smeared. **Deskewing** re-expresses every point as if measured at one instant, `t_ref`.

```c
Quat q_ref_inv = quat_conj(imu_rotation_at(imu, t_ref));
Vec3 v_body = first ? v3(0, 0, 0) : mat3_apply_t(&T_pred->R, v_map); /* constant-velocity translation */
for (size_t i = 0; i < n; i++) {
    Quat rel = quat_mul(q_ref_inv, imu_rotation_at(imu, times[i])); /* body(t_i) -> body(t_ref) */
    Vec3 p = quat_rotate(rel, pts[i]);
    out[i] = v3_add(p, v3_scale(v_body, times[i] - t_ref));
}
```

For each point, ask the IMU history for the orientation at *that point's* time. The rotation `conj(q_ref) · q_i` is "the rotation from where I was facing at the point's instant into where I was facing at `t_ref`". Applying each point's own rotation to itself fixes the rotational smear.

Translation too, using the constant-velocity estimate: a point measured `Δt` after `t_ref` was taken from a spot `v·Δt` further along, so shift it by that (`v_body` is the velocity rotated into the scanner's frame). Skipped for the first scan, where we do not know the velocity.

In the 14-second simulated walk, switching deskew off (`--no-deskew`) raised the position error from **0.9 cm to 5.7 cm** RMS, about 6× worse.

## `maybe_refresh_target`: choosing what to match against (lines 125–144)

```c
if (m->target.valid && m->since_target < cfg->target_refresh) return;
if (m->map.used == 0) return;
```

Rebuilding the target is expensive; do it only every 2 accepted scans.

```c
VoxelGrid thin;
voxelgrid_init(&thin, cfg->voxel_icp);
for (size_t i = 0; i < m->map.cap; i++) {
    const VoxelCell *c = &m->map.cells[i];
    if (c->key < 0) continue;
    Vec3 p = v3(c->sx / c->count, c->sy / c->count, c->sz / c->count);
    if (v3_norm(v3_sub(p, center)) < cfg->target_radius) voxelgrid_add(&thin, p);
}
```

Walk the map's hash table; for every occupied cube take its centroid; keep only those within 15 m of where we expect to be (so the work does not grow without limit as the map grows) and re-thin them into 15 cm cubes with a temporary grid.

```c
PointCloud pc;
pc_init(&pc);
voxelgrid_to_cloud(&thin, &pc);
voxelgrid_free(&thin);
target_build(&m->target, &pc, cfg->voxel_icp * cfg->normal_radius_factor, cfg->normal_max_nn);
```

Turn the thinned grid into a point cloud, free the temporary grid, and hand the cloud to `target_build`, which takes ownership, computes a **normal** for every point (neighbours within 45 cm, up to 30) and builds the KD-tree. The previous target is released first, inside `target_build`.

## `tilt_correct`: using gravity to stop tilt drifting (lines 147–157)

ICP knows nothing about which way is up; small tilt errors could accumulate. The IMU *does* know (gravity).

```c
Vec3 up_body = quat_rotate(quat_conj(R_imu_ref), v3(0, 0, 1));
Vec3 up_map = mat3_apply(&T.R, up_body);
```

The IMU says "up, in the scanner's own axes, is `R_imuᵀ · e_z`". Our pose rotates body vectors into the map frame, so `up_map` is where our current pose thinks up is, in map coordinates. If our tilt is perfect this equals `(0, 0, 1)`.

```c
Vec3 axis = v3_cross(up_map, v3(0, 0, 1));
double s = v3_norm(axis);
if (s < 1e-9) return T;
double angle = atan2(s, up_map.z);
Mat3 corr = mat3_from_rotvec(v3_scale(axis, angle * m->cfg.tilt_gain / s));
T.R = mat3_mul(corr, T.R);
```

The cross product gives the axis that tilts `up_map` toward `e_z`; the angle between them comes from `atan2`. We apply only **10 % of the correction** each scan (`tilt_gain`) so a brief accelerating moment, when the IMU is momentarily wrong, cannot throw the pose. Only orientation is changed, not position. (Yaw is untouched because gravity cannot see it.) `Pose T` is passed by value, so we modify our copy and return it.

## `add_to_map` (lines 171–173)

```c
for (size_t i = 0; i < n; i++) voxelgrid_add(&m->map, pose_apply(&m->T, pts_base[i]));
```

`p_map = R·p_base + t` for every point, straight into the voxel grid. Each point is added to its 10 cm cube's running sum and count, so repeated visits to the same surface merge instead of piling up, and the map stays a manageable size. Unlike the Python version, which re-thinned the entire map after every scan, the cost here depends only on the number of *new* points.

---

## The start-up phase, and why it exists

The VLP-16 on your plate sweeps a **vertical fan**; the motor slowly turns that fan about the vertical axis. At the start the map is only one thin slice: nothing in it says how far to the *side* of that slice you are. If you start walking right away, ICP has nothing to hold on to sideways and the pose slides.

After the motor has turned about 180°, the map holds slices at every angle and every direction is constrained. So until ≥ 90 % of the half-turn has been seen, the program pins the position (`init_sigma_t = 2 cm`) and only builds the map. The status line says `INITIALIZING nn%`; keep the scanner still until it disappears. The faster the motor, the shorter the wait.

I only found this by testing: in the first version of the simulation the pose stalled and then jumped. Printing what ICP *wanted* to do at each scan (instead of guessing) showed the early map was the problem, not the code.
