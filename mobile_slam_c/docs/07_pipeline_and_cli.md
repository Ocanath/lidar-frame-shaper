# 07: Gluing it together (`pipeline.c`, `mobile_scan.c`, `rxqueue.c`, `platform.c`, `output.c`, `tests/`)

---

# Part A: `pipeline.h` and `pipeline.c`

The conductor. It receives raw datagrams, routes them to the right decoder, keeps the clocks and buffers, and hands finished scans to the mapper. The same code is used for live mode and replay, which is what makes replay trustworthy.

> **C lessons in this file.** The last pieces of everyday C: arrays of structs, ring buffers, strings built safely, the command line, function pointers, `void *`, threads, signals, and macros that look like functions. Chapter 02 sections 4 to 6 prepare you for it.


## `PipelineConfig` and `Pipeline`

`PipelineConfig` holds the settings you can change from the command line: the distance unit, the `zadjust` angle, the IMU mounting rotation (`imu_rpy_deg`), a manual IMU time shift, scan length (0.5 s), whether to use the IMU, how long to wait for slow IMU data (`imu_wait_s`), and the nested `MapperConfig`. `pipeline_config_default` (lines 6–13) fills in the defaults.

```c
typedef struct {
    PipelineConfig cfg;
    LogFn log;
    ImuOrientation imu;
    ClockSync lidar_sync, imu_sync;
    ScanAssembler assembler;
    Mapper mapper;
    Scan pending[PENDING_CAP];
    int pend_head, pend_count;
    ...
    LidarPacket pkt;        /* scratch space reused for every packet (it is ~15 KB) */
    Vec3 base_pts[MAX_POINTS_PER_PACKET];
    double times[MAX_POINTS_PER_PACKET];
} Pipeline;
```

One struct contains one of every component, so the whole program state is in one place. Note that the components are stored **inside** the struct (not as pointers): `ImuOrientation imu;` is the filter itself. The big scratch buffers (`pkt`, `base_pts`, `times`) live here too, so decoding a packet never needs `malloc`, and never puts 15 KB on the stack.

> **C lesson: structs nested inside structs, and putting a big one on the heap.**
>
> `Pipeline` contains an `ImuOrientation`, two `ClockSync`s, a `Mapper` and an array `Scan pending[PENDING_CAP]` **inside it**, not as pointers. Fields of fields are reached by chaining: `p->mapper.lost_streak`, `p->imu.ready`. Because it is large (it holds a 15 KB packet), `pipeline_create` allocates it on the heap with `xcalloc(1, sizeof *p)`, one zero-filled element of the right size. The `calloc` zero-fill is a feature here: every counter, flag and pointer inside starts at 0 or `NULL`, so nothing is left uninitialised.


`LogFn` is a **function pointer**: `typedef void (*LogFn)(const char *msg);` means "a pointer to a function that takes a string and returns nothing". The pipeline calls `p->log(msg)` without knowing whether that prints to the screen, writes to a file, or (when `NULL`) does nothing. The tests pass `NULL` to stay quiet; `mobile_scan` passes a function that does `puts`.

## `pipeline_create` (lines 15–27)

```c
Pipeline *p = (Pipeline *)xcalloc(1, sizeof *p);
...
Quat extrinsic = quat_from_euler_xyz(DEG2RAD(cfg->imu_rpy_deg[0]), DEG2RAD(cfg->imu_rpy_deg[1]),
                                     DEG2RAD(cfg->imu_rpy_deg[2]));
imu_init(&p->imu, extrinsic);
clocksync_init(&p->lidar_sync, 3600000000LL, 2e-4); /* the LiDAR clock wraps every hour */
clocksync_init(&p->imu_sync, 0, 2e-4);              /* the IMU clock does not */
scan_assembler_init(&p->assembler, cfg->scan_period);
mapper_init(&p->mapper, &cfg->mapper);
```

`xcalloc` allocates the struct **zero-filled** (a `Pipeline` is large, so it lives on the heap) and `pipeline_destroy` (lines 29–36) frees everything in the reverse order. The settings are *copied* into the pipeline, so the caller's config can go away. Note the two **separate** `ClockSync` objects: the LiDAR clock wraps every hour (3,600,000,000 µs), the IMU clock does not.

`pending` is a **ring buffer** of scans (a fixed array of 32 `Scan`s with `pend_head` and `pend_count`): scans wait in it for IMU data to catch up. Taking the oldest is `pending_pop`, which just advances `pend_head` with wrap-around (`% PENDING_CAP`). Pushing writes at `(pend_head + pend_count) % PENDING_CAP`. No memory is allocated or moved. If it ever overflowed, the oldest scan would be freed and dropped rather than growing without limit.

> **C lesson: a ring buffer, run it yourself.**
>
> A fixed array used as a queue. `head` marks the oldest item and `count` how many are stored. Pushing writes at `(head + count) % CAP`; popping reads at `head` and moves it forward, again with `%` so it wraps back to slot 0 after the last slot. Nothing is ever moved or allocated:
>
> ```c
> /* ex27_ring.c */
> #include <stdio.h>
>
> #define CAP 4
>
> typedef struct { int items[CAP]; int head, count; } Ring;
>
> static int ring_push(Ring *r, int v)
> {
>     if (r->count == CAP) return 0;                    /* full: refuse */
>     r->items[(r->head + r->count) % CAP] = v;         /* just after the newest item, wrapping */
>     r->count++;
>     return 1;
> }
>
> static int ring_pop(Ring *r, int *out)
> {
>     if (r->count == 0) return 0;
>     *out = r->items[r->head];
>     r->head = (r->head + 1) % CAP;                    /* advance, wrapping */
>     r->count--;
>     return 1;
> }
>
> int main(void)
> {
>     Ring q = {0};
>     int v;
>     for (int i = 1; i <= 5; i++)
>         printf("push %d: %s\n", i, ring_push(&q, i) ? "ok" : "full, dropped");
>     ring_pop(&q, &v);  ring_pop(&q, &v);              /* head moves to slot 2 */
>     ring_push(&q, 6);  ring_push(&q, 7);              /* these land in slots 0 and 1: wrapped */
>     printf("slots: %d %d %d %d (head=%d)\n", q.items[0], q.items[1], q.items[2], q.items[3], q.head);
>     while (ring_pop(&q, &v)) printf("pop %d\n", v);
>     return 0;
> }
> ```
>
> ```text
> push 1: ok
> push 2: ok
> push 3: ok
> push 4: ok
> push 5: full, dropped
> slots: 6 7 3 4 (head=2)
> pop 3
> pop 4
> pop 6
> pop 7
> ```
>
> Items come out in the order they went in (3, 4, 6, 7) even though 6 and 7 sit *before* 3 and 4 in the array. The real queue in `rxqueue.c` is the same code with a mutex around it, and its slots hold datagrams instead of `int`s.


## `pipeline_feed` (lines 117–122)

```c
p->now = rx_s;
if (stream == STREAM_LIDAR) on_lidar(p, rx_s, payload, len);
else if (stream == STREAM_IMU) on_imu(p, rx_s, payload, len);
drain(p, 0);
```

The single entry point. `now` is "the arrival time of the most recent datagram", the pipeline's idea of the current time. (In replay this comes from the file, so timeouts behave exactly as they did live.) After handling the packet, try to process any waiting scans.

## `on_lidar` (lines 61–74)

1. Decode the packet into the scratch `p->pkt`; if it is malformed count it as bad.
2. `t_pkt = clocksync_to_local(&p->lidar_sync, p->pkt.ts_us, rx_s)`: the packet's timestamp converted onto the Pi's clock.
3. `p->times[i] = t_pkt + p->pkt.t_off_s[i]`: **every point's own time** (packet time + its firing offset).
4. `lidar_to_base(...)`: points into the base frame, using each point's motor angle.
5. `scan_assembler_add(...)`: when a full 0.5 s chunk is ready it fills in a `Scan` (which now owns its arrays) and we push it onto `pending`.

## `on_imu` (lines 76–87)

Decode, convert the timestamp (plus the optional manual offset), feed the filter. It prints a one-time message when the filter finishes its start-up calibration.

## `drain` (lines 90–115): why this function exists

A scan covers 0.5 s of LiDAR time. The IMU packets for that same 0.5 s might still be **in flight** (a different path, slower) when the LiDAR data arrives. If we processed the scan immediately the IMU history would not cover it. So:

```c
if (!p->imu.ready || scan->t_start < imu_first_time(&p->imu)) {
    scan_free(scan); /* no IMU history for this scan: it can never be used, skip it */
    pending_pop(p);
    ...
    continue;
}
```

Scans from before the IMU finished calibrating cannot be used (no orientation history), so they are freed and discarded. A one-time warning appears if the IMU never shows up.

```c
int covered = imu_last_time(&p->imu) >= scan->t_end;
int timed_out = (p->now - scan->rx_s) > p->cfg.imu_wait_s;
if (!covered && !timed_out && !force) return; /* IMU samples for this scan are still in flight */
```

If the IMU has not reached the end of the scan yet, **wait** (return and try again on the next packet). But do not wait forever: after 1 s, process anyway (the IMU history is clamped to its latest value). `force` (used at shutdown) processes everything immediately.

```c
mapper_process(&p->mapper, scan, use_imu ? &p->imu : NULL, &p->last);
...
scan_free(scan);
pending_pop(p);
```

Finally hand the scan to the mapper, then free it: the pipeline owns the scan until this point.

**Embedded lesson:** whenever two sensor streams with different latencies must be combined, you need a place to hold the faster one until the slower catches up, plus a timeout so one dead sensor cannot stall everything.

## `pipeline_status_line` (lines 127–146)

Builds the once-a-second progress message with `snprintf` (which, unlike `sprintf`, never writes past the end of the buffer you give it): packet counts, scans processed, position, yaw (`atan2(R[1][0], R[0][0])`, the heading from the rotation matrix), match quality, `INITIALIZING nn%`, or a warning if several scans in a row were rejected. After each `snprintf` it checks whether the buffer is already full before appending more.

> **C lesson: building a string safely.**
>
> `snprintf(buffer, size, format, ...)` never writes more than `size` bytes (including the terminating `'\0'`), and **returns the length it *wanted* to write**. If that is bigger than `size`, the text was cut off:
>
> ```c
> /* ex31_snprintf.c */
> #include <stdio.h>
>
> int main(int argc, char **argv)
> {
>     (void)argv;
>     char buf[16];
>     int n = snprintf(buf, sizeof buf, "scan number %d", 100000 + argc);
>     printf("wanted %d characters, the %zu-byte buffer holds \"%s\"\n", n, sizeof buf, buf);
>     return 0;
> }
> ```
>
> ```text
> wanted 18 characters, the 16-byte buffer holds "scan number 100"
> ```
>
> `pipeline_status_line` builds its message in pieces with the pattern `n += snprintf(buf + n, size - (size_t)n, ...)`: `buf + n` is "the end of what is written so far" (pointer arithmetic) and `size - n` is the space left. Because `n` is the length it *wanted*, the code checks whether the buffer is already full before appending more, otherwise `size - n` could go negative (and, being unsigned, wrap to an enormous number: the trap from doc 05).


---

# Part B: `mobile_scan.c`: options, replay, and threads

## Command-line options (lines 38–124)

`main` receives `argc` (how many words were typed) and `argv` (an array of those words as strings). `parse_args` walks through them: `strcmp(a, "--voxel") == 0` compares strings (never use `==` on strings in C, it compares addresses), and `need_double` converts the next word with `strtod`, checking that the *whole* word was a number. An unknown option prints a message and exits with code 2. `--help` prints the list.

> **C lesson: the command line, run it yourself.**
>
> `main` can be declared as `int main(int argc, char **argv)`. `argc` counts the words typed (the program's name is word 0, so it is always at least 1) and `argv` is an array of strings, one per word. `char **argv` reads as "pointer to pointer to char", an array of strings, each string being a `char *`.
>
> ```c
> /* ex28_args.c */
> /* args: --voxel 0.25 --no-imu */
> #include <stdio.h>
> #include <stdlib.h>
> #include <string.h>
>
> int main(int argc, char **argv)
> {
>     double voxel = 0.15;
>     int use_imu = 1;
>     for (int i = 1; i < argc; i++) {
>         if (strcmp(argv[i], "--voxel") == 0 && i + 1 < argc) {
>             char *end;
>             voxel = strtod(argv[++i], &end);        /* end is set to the first character NOT used */
>             if (*end != '\0') { fprintf(stderr, "not a number: %s\n", argv[i]); return 2; }
>         } else if (strcmp(argv[i], "--no-imu") == 0) {
>             use_imu = 0;
>         } else {
>             fprintf(stderr, "unknown option %s\n", argv[i]);
>             return 2;
>         }
>     }
>     printf("voxel = %.2f, use_imu = %d (argc = %d)\n", voxel, use_imu, argc);
>     return 0;
> }
> ```
>
> Run as `./ex28_args --voxel 0.25 --no-imu` (the second comment line of the file records those arguments):
>
> ```text
> voxel = 0.25, use_imu = 0 (argc = 4)
> ```
>
> Walk through it: word 0 is the program name, so the loop starts at `i = 1`. `strcmp(...) == 0` tests for an exact match (never `==` on strings). `argv[++i]` steps to the *next* word and uses it as the value. `strtod` converts text to a `double` and sets `end` to the first character it could not use, so `*end != '\0'` means "there was junk after the number", which is how `mobile_scan` rejects `--voxel abc`. Returning 2 tells the shell something was wrong with the arguments.


## `run_replay` (lines 132–158)

```c
while (recreader_next(r, &stream, &rx_s, payload, &len)) {
    pipeline_feed(pipe, stream, rx_s, payload, len);
    ...
}
recreader_close(r);
pipeline_flush(pipe);
```

Read each recorded datagram and feed it, exactly as live mode does. At the end `pipeline_flush` forces any waiting scans through.

## The platform layer (`platform.h`, `platform.c`)

Threads, sockets and clocks are the one place where the operating system matters. `platform.h` defines a tiny API (`plat_thread_start`, `plat_mutex_lock`, `plat_udp_listen`, `plat_now_s`...) and `platform.c` has two implementations selected by `#ifdef _WIN32`: POSIX (Linux, the Pi) and Windows. The rest of the program never mentions pthreads or Winsock. On the Pi only the POSIX half is compiled. Having both let me test live mode on a Windows PC before you build it on the Pi.

> **C lesson: `void *`, function-pointer types, and why the trampoline allocates.**
>
> `void *` is C's "pointer to anything", used when a function must accept data of any type and cannot know it. `plat_thread_start` takes a function and a `void *arg` to give it:
>
> ```c
> typedef void (*PlatThreadFn)(void *arg);
> typedef struct { PlatThreadFn fn; void *arg; } ThreadStart;
> ```
>
> The first line reads: `PlatThreadFn` is a pointer to a function that takes a `void *` and returns nothing. The OS wants a different shape of function (`void *f(void *)` on Linux), so the project's `thread_trampoline` is a small adaptor that unpacks a `ThreadStart` and calls the user's function. **Why allocate the `ThreadStart` on the heap with `malloc`?** The new thread starts *later*, possibly after `plat_thread_start` has returned and its local variables have vanished from the stack. A pointer to a local would dangle (chapter 02). A heap block lives until the new thread `free`s it, which is the first thing the trampoline does.


Two details worth knowing from the POSIX half:

```c
static void *thread_trampoline(void *p) { /* pthreads wants `void *f(void *)`; our API is `void f(void *)` */
```

`pthread_create` insists on a specific function signature, so a small "trampoline" function adapts our simpler signature to it. And `plat_now_s` uses `clock_gettime(CLOCK_MONOTONIC, ...)`: a clock that only moves forward and does not jump when someone changes the date, which is exactly what we want for measuring time between packets.

## `listener_main`: the "producer" (lines 168–186)

```c
PlatSocket s = plat_udp_listen(a->port, a->rcvbuf, 200); /* 200 ms timeout so we notice `stop` */
...
while (!atomic_load(a->stop)) {
    int n = plat_udp_recv(s, buf, sizeof buf);
    if (n < 0) break;
    if (n == 0) continue; /* timeout: loop around and re-check `stop` */
    rxq_push(a->queue, a->stream, plat_now_s(), buf, (size_t)n);
}
```

- `plat_udp_listen` makes a UDP socket (`SOCK_DGRAM`), asks the OS for a bigger receive buffer (`SO_RCVBUF`: 4 MB for LiDAR), and binds it to the port on every network interface (`INADDR_ANY`, "0.0.0.0"). The OS stores incoming datagrams in that buffer while our program is busy, so brief slow-downs do not lose packets.
- The 200 ms receive timeout (`SO_RCVTIMEO`): `recv` would otherwise block forever; waking every 0.2 s lets the thread notice `stop` and exit cleanly.
- **`plat_now_s()` is called the instant the packet is received.** This is the `rx_s` that clock sync depends on. We stamp it here, in the thread that does nothing else, so processing delays in the main thread do not corrupt the timestamps.
- `rxq_push` drops the packet if the queue is full instead of blocking the socket.
- `stop` is an `atomic_int` (from `<stdatomic.h>`): a variable that one thread can set and another read safely without a lock. Reading a plain `int` that another thread writes is a *data race*, which is undefined behaviour in C.

One listener thread runs for LiDAR and one for the IMU. Both receive their arguments through a `ListenerArgs` struct passed as `void *arg`: the standard C way to hand several values to a thread.

> **C lesson: threads, races, and mutexes, run it yourself.**
>
> A **thread** is a second path of execution inside your program, sharing its memory. That is the danger: two threads doing `counter++` at once can both read the old value, both add 1, and both write it back, **losing an update**. That is a *data race*, and it is undefined behaviour. A **mutex** (mutual exclusion lock) lets only one thread into a *critical section* at a time:
>
> ```c
> /* ex29_threads.c */
> #include <stdio.h>
> #include <pthread.h>
>
> static long counter = 0;
> static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
>
> static void *worker(void *arg)
> {
>     (void)arg;                              /* unused parameter: silences the warning */
>     for (int i = 0; i < 100000; i++) {
>         pthread_mutex_lock(&lock);
>         counter++;                          /* critical section: one thread at a time */
>         pthread_mutex_unlock(&lock);
>     }
>     return NULL;
> }
>
> int main(void)
> {
>     pthread_t a, b;
>     pthread_create(&a, NULL, worker, NULL);
>     pthread_create(&b, NULL, worker, NULL);
>     pthread_join(a, NULL);                  /* wait for each thread to finish */
>     pthread_join(b, NULL);
>     printf("counter = %ld (expected 200000)\n", counter);
>     return 0;
> }
> ```
>
> ```text
> counter = 200000 (expected 200000)
> ```
>
> Compile on the Pi with `gcc ex29_threads.c -o ex29 -pthread`. Remove the two lock lines and the total comes out lower and different on every run. `rxqueue.c` uses a mutex in exactly this way, plus a condition variable so the consumer can sleep instead of polling. For a single flag that one thread sets and another reads, the lighter-weight `atomic_int` is enough (`stop` in `listener_main`).


## `rxqueue.c`: the queue between the threads

```c
typedef struct {
    RxItem *items;
    size_t cap, head, count;
    unsigned long dropped;
    PlatMutex lock;
    PlatCond not_empty;
} RxQueue;
```

A **ring buffer** of 8,192 datagram slots (about 17 MB, allocated once). `head` is the next item to pop, `count` how many are waiting; a push writes at `(head + count) % cap`. Two threads touch it at once, so every operation is wrapped in a **mutex** (mutual exclusion lock): only the thread holding the lock may touch the queue; the other waits.

```c
int rxq_pop(RxQueue *q, RxItem *out, int timeout_ms) {
    plat_mutex_lock(&q->lock);
    if (q->count == 0) plat_cond_wait_ms(&q->not_empty, &q->lock, timeout_ms);
    if (q->count == 0) {               /* timed out (or woke spuriously) with nothing to do */
        plat_mutex_unlock(&q->lock);
        return 0;
    }
    ...
```

When the queue is empty the consumer should *sleep*, not spin in a loop burning the CPU. A **condition variable** does this: `plat_cond_wait_ms` atomically releases the mutex and sleeps until another thread calls `plat_cond_signal` (which `rxq_push` does after adding an item) or the timeout passes, then re-takes the mutex before returning. It may also wake spuriously, which is why the code **checks `count` again** afterwards instead of assuming there is an item.

## `run_live`: the "consumer" (lines 191–240)

```c
if (rxq_pop(&queue, &item, 200)) {
    if (rec) recorder_write(rec, item.stream, item.rx_s, item.data, item.len);
    pipeline_feed(pipe, item.stream, item.rx_s, item.data, item.len);
}
```

This is the classic **producer–consumer** pattern. The two listener threads (producers) put datagrams on one thread-safe queue; the main thread (consumer) takes them out **in arrival order** and processes them. Using a single queue guarantees a single, consistent order and means only one thread ever touches the pipeline's state, so no locks are needed there.

The loop also prints status once a second, autosaves every 30 s, stops after `--duration` seconds if given, and exits when `g_interrupted` is set.

```c
static volatile sig_atomic_t g_interrupted = 0;
static void on_sigint(int sig) { (void)sig; g_interrupted = 1; }
...
signal(SIGINT, on_sigint);
```

Pressing **Ctrl+C** sends the `SIGINT` signal. A *signal handler* is a function the OS runs at an arbitrary moment, interrupting whatever the program was doing, so it must do almost nothing. Ours only sets a flag (`sig_atomic_t` is the one integer type guaranteed safe to write there); the main loop notices the flag, sets the listeners' `stop`, joins the threads (`plat_thread_join` waits for them to finish), flushes pending scans, writes the files and exits cleanly.

> **C lesson: `volatile`, signals, and why handlers do almost nothing.**
>
> A signal handler can interrupt your program **between any two instructions**, even in the middle of `malloc`. Almost nothing is safe to call there, so the rule is: set a flag and return, and let normal code do the work. Two keywords make that flag safe:
>
> - **`volatile`** tells the compiler "this variable can change behind your back; always actually read it". Without it the optimiser may notice that the loop never changes `g_interrupted`, read it once, and loop forever.
> - **`sig_atomic_t`** is the integer type that the standard guarantees can be written in one indivisible step.
>
> This is the one global variable in the project, and it exists only because a signal handler has no other way to communicate with the rest of the program.


(The *GIL* of the Python version is gone: C threads genuinely run in parallel on different cores. We still only let one thread touch the pipeline, which is why the design stays simple.)

---

# Part C: `output.c`

The Python version called laspy and Open3D to write files. We write the formats ourselves; both are a fixed header followed by an array of fixed-size records.

## `save_las` (lines 28–79)

LAS is the standard LiDAR point-cloud format. We write **LAS 1.2, point format 0**: a 227-byte header, then 20 bytes per point.

```c
uint8_t h[LAS_HEADER_SIZE];
memset(h, 0, sizeof h);
memcpy(h, "LASF", 4);                                     /* file signature */
h[24] = 1; h[25] = 2;                                     /* version 1.2 */
put_u16(h + 94, LAS_HEADER_SIZE);                         /* header size */
put_u32(h + 96, LAS_HEADER_SIZE);                         /* offset to the first point record */
put_u32(h + 107, (uint32_t)n);                            /* number of point records */
```

The header is just 227 bytes in a fixed layout. We build it in a byte array, zero it, and write each field it needs at its official byte offset (the `put_u16`, `put_u32`, `put_f64` helpers are the mirror image of the `rd_` readers from doc 03: they store numbers little-endian). Everything we do not use stays zero.

> **C lesson: writing numbers byte by byte (the mirror of the readers).**
>
> The `put_` helpers are the exact inverse of the `rd_` readers in doc 03:
>
> ```c
> static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
> static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
> ```
>
> `(uint8_t)v` keeps only the low 8 bits (the first byte); `v >> 8` moves the next byte down to the bottom, ready to be cut off in the same way. In `put_u32` the loop does it four times with a growing shift, `8 * i`. Writing the bytes explicitly means the file is little-endian on every CPU, and `memset(h, 0, sizeof h)` before filling in the header guarantees every unused byte is zero rather than leftover memory.


```c
put_u32(rec + 0, (uint32_t)(int32_t)llround((pts[i].x - mn.x) / scale));
```

Coordinates are stored as **integers**: `stored = (metres − offset) / scale`, with scale 0.001 (1 mm). The *offset* is the minimum of the data so the integers stay small and positive. Same idea as the fixed-point numbers in doc 03. A reader recovers the position as `stored × scale + offset`. The header also records the minimum and maximum of each axis. I checked the result by loading it with the `laspy` library and with Open3D: both read the same points back, to within the 0.5 mm that rounding to a millimetre allows.

## `save_ply`, `save_trajectory_tum`, `save_all`

- `save_ply`: a text header (`ply`, `format binary_little_endian 1.0`, `element vertex N`, three float properties) followed by N × 12 bytes. Good for quick viewing.
- `save_trajectory_tum`: one text line per pose: `time x y z qx qy qz qw`. This is the "TUM" format that standard trajectory-evaluation tools read. The orientation comes from `quat_from_mat3`.
- `save_all`: extracts the map from the voxel grid (`mapper_map_points`), calls the three writers into `scan_output/` by default (creating the folder with `plat_mkdir`), and reports success or failure through the log function.

---

# Part D: `tests/`: testing without hardware

You cannot debug a mapping algorithm by staring at real data when you do not know the true answer. A **simulator** gives a ground truth to compare against.

`tests/sim.c` builds a virtual room (10×8×3 m with five boxes in it), moves a virtual scanner along a known path, and for every laser shot calculates by **ray casting** where the beam would hit (`cast_ray`: the intersection of a ray with each box and the room's walls, using the "slab" method). It writes out the result as **real packets**: 12 blocks of 103 bytes, little-endian fields, 24-bit Q14 motor angle, hourly-wrapping timestamp. It also generates IMU packets with realistic noise and a deliberate gyro bias, and gives the two devices unrelated clocks plus random network delay. A small random number generator (`xorshift` for uniform numbers, Box–Muller to turn them into Gaussian noise) is built in, so a run is repeatable from its seed.

Because the packets look exactly like the real ones, running them through the same pipeline tests everything: decoding, clock sync, calibration, deskew, ICP.

`tests/test_main.c` has no framework: a `CHECK` macro counts a failure and carries on, and `RUN` prints `ok` or `FAILED` per test. There are **145 checks in 20 tests**:

> **C lesson: macros that look like functions.**
>
> The test macros show three preprocessor tricks:
>
> ```c
> #define CHECK(cond)                                                                    \
>     do {                                                                               \
>         g_checks++;                                                                    \
>         if (!(cond)) { g_failed++; printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
>     } while (0)
> ```
>
> - A trailing `\` continues the macro on the next line.
> - `#cond` turns the **argument's text** into a string, so a failing check can print the expression you wrote. `__FILE__` and `__LINE__` are filled in by the preprocessor with the file name and line number of the *use*.
> - The `do { ... } while (0)` wrapper makes the macro behave like one statement. It runs exactly once, and it lets you write `if (x) CHECK(y); else ...` without the semicolon or the braces breaking the `if`. It is the standard way to write a multi-statement macro.
>
> Because a macro pastes text, `CHECK(f(x))` evaluates `f(x)` where it is written, and a macro argument with side effects can be evaluated twice. That is why `CHECK_NEAR` copies its arguments into temporaries (`double _a = (a), ...`) first.


- the byte decoding (including a negative motor angle),
- the clock sync across the hour wrap,
- the IMU filter (gravity pulls tilt to truth; gyro integration gives 60° after 2 s at 30°/s; bias is found),
- every piece of the toolbox: rotation conversions, Slerp, the linear solver, the eigen-solver, the voxel grid (including growth past 50,000 cubes), the KD-tree checked against brute-force search, the scan assembler, the recording round trip, the LAS header layout,
- ICP recovering a known pose from a synthetic room corner to within 1 mm,
- end to end: the recovered path is within a centimetre of the true one (0.9 cm RMS, 0.23° maximum yaw error in my runs) and the map has the right dimensions.

Build and run them with `make test`.

## How I checked the C port against the Python version

Because the recording format is identical, I fed **the same recording** to both programs. The timestamps agreed to 0.5 µs, positions agreed to 1.1 cm RMS (largest difference 1.7 cm), and rotations to within 0.16°. Against the simulator's ground truth the C version had 1.0 cm RMS error and the Python version 1.3 cm. The likely causes are the voxel map (true running averages instead of repeated re-thinning) and floating-point rounding, which ICP amplifies a little; I did not isolate which matters more. I also ran the tests under the compiler's undefined-behaviour checker and Microsoft's AddressSanitizer (which detects out-of-bounds reads and writes), and built everything for 64-bit and 32-bit Raspberry Pi targets with every warning treated as an error.

---

# Performance and what has not been tested

On this Windows PC a 30-second simulated walk (22,600 LiDAR packets) replays in **4.4 s**: about 77 ms per 0.5 s scan, or roughly 7× faster than real time. Where the time goes (profiling a scratch copy):

| Step | Time for 57 scans |
|---|---|
| Rebuild the ICP target, including normals (28 times) | 1.4 s |
| ICP iterations | 1.2 s |
| Deskew (IMU lookup per point) | 0.6 s |
| Add to map | 0.3 s |
| Thin the scan (voxel) | 0.3 s |

**I have not run this on a Raspberry Pi.** A Pi 4 core is several times slower than a desktop core, and the sensor programs share its CPU, so real-time operation there is plausible but not proven. The target rebuild is the cost that grows with the size of the surroundings. If it falls behind, these options reduce the work:

- `--voxel 0.25` (coarser registration clouds: measured 30% faster on the PC),
- `--target-radius 8` (match against less of the map; this helps in large spaces, and made no difference in the small simulated room),
- `--scan-period 1.0` (half as many scans per second),
- build with `make NATIVE=1` on the Pi itself, and run `mobile_scan` at a higher priority (`nice -n -5`).

Also untested: real LiDAR and IMU hardware. The things to check on the first real run are the distance unit (0.002 versus 0.01), the IMU axis orientation (`--imu-rpy-deg`), the motor-angle sign, and the clock offset between the two streams (`--imu-time-offset`). The live (network) mode was tested on a Windows PC over the loopback address: a sender replayed 11,949 simulated datagrams in real time and every one arrived and was mapped. The Ctrl+C shutdown was tested by having the program raise `SIGINT` against itself (the handler, the flag, the thread joins and the clean exit all worked); pressing Ctrl+C in a real terminal was not tried. The Linux build was compiled for the Pi but not run; if anything misbehaves there, the POSIX half of `platform.c` is the first place to look.

---

# Where to go from here (suggested exercises)

1. **Print one decoded packet** (`decode_lidar_packet` on a recorded payload) and check that the point count and ranges make sense.
2. **Change `--scan-period`** to 0.2 and 1.0 on a replay and watch the status line `fit` values and final map.
3. **Turn deskew off** (`--no-deskew`) and compare a map made while you rotate the scanner.
4. **Plot the IMU orientation** (`hist_t`, `hist_q`) from a replay to see drift while the scanner sits still.
5. **Speed up the target rebuild.** Most of the time is spent recomputing normals for points that have not changed since the last rebuild. Cache them per voxel in the map instead.
6. **Add loop closure.** Today's program is odometry: errors accumulate. When the scanner returns to a place it has been, you could detect that, match the two scans, and spread the correction back along the path (pose-graph optimisation). That is the step from "odometry" to full SLAM.
