# 00: Big picture: what this program is trying to do (the C version)

## The data flow

```
 Raspberry Pi (everything runs here)
 ───────────────────────────────────────────────────────────────────────────────

 VLP-16 ──► lidar_frame_parser ──UDP localhost:9000──►  thread A: listener ─┐
            (adds motor angle)                                              │  one queue
 BMI088 ──► bmi088_test ─────────UDP localhost:5005──►  thread B: listener ─┤  (arrival order)
                                                                            ▼
                                             main thread: mobile_scan  pipeline_feed()
                                               │
              LiDAR packet ─► decode ─► clock sync ─► base-frame points ─► scan assembler
              IMU packet   ─► decode ─► clock sync ─► imu filter (keeps a history)
                                               │
                a 0.5 s "scan" is ready ───────┘
                                               ▼
              mapper_process():  predict pose ► deskew ► ICP vs map ► check ► update map
                                               ▼
                                 map.las / map.ply / trajectory.tum
```

Because the sensor programs and `mobile_scan` share one machine, the UDP packets travel over the *loopback* address (`127.0.0.1`, "localhost") and never touch a network cable. You point the forwarder in `lidar_frame_parser` at `127.0.0.1` port 9000, and start `bmi088_test` with `127.0.0.1 5005`.

---

## What this is

Read this first. The other files walk through the code line by line; this one gives you the map.

This is a C rewrite of the Python `mobile_slam` program, so it can run **on the Raspberry Pi** next to `lidar_frame_parser` and the motor controller. It does exactly the same job. The difference is that everything the Python version borrowed from numpy, scipy, Open3D and laspy is now code in this project that you can read.

---

## How this series teaches C

These documents do two jobs at once: they explain **what the program does** and they teach **the C language** from nothing, using the program as the worked example. You do not need to know any C.

| Doc | What it is | Read it when |
|---|---|---|
| **00** (this one) | the big picture and vocabulary | first |
| **01** C from zero, part 1 | programs, types, decisions, loops, functions, arrays, strings | before any source file |
| **02** C from zero, part 2 | pointers, structs, memory (`malloc`), headers and modules, bits and bytes | before any source file |
| **03** to **07** | the source files, line by line | in order, after 01 and 02 |
| **08** | one-page C cheat sheet and a "where does this idea appear" index | any time |

**How the lessons work.** In docs 03 to 07 the explanation of the code is interrupted, wherever a new C idea first appears, by a green box starting **"C lesson"**. Each box teaches that one idea with a tiny example, then points back to the line of the project that uses it. Skip a box if you already know the idea; come back to it if a later line puzzles you.

**Run the examples.** Every complete program in these documents (the ones that start with a comment like `/* ex10_pointers.c */`) is saved in `docs/examples/`, was compiled with warnings as errors, and was run to produce the output shown. Compile one like this, on the Pi or on any machine with `gcc`:

```
gcc -std=c11 -Wall -Wextra docs/examples/ex10_pointers.c -o ex10 -lm
./ex10
```

The best way to learn C is to change an example and see what happens. Each chapter ends with questions to try.

---

## The problem, from first principles

Your scanner measures **one thing**: "something is `d` metres away in direction `(azimuth, elevation)`", about 300,000 times per second. Each of those is a **point**, and every point is measured **relative to the scanner at that instant**.

If the scanner never moves, that is enough: stack all the points and you have a map.

If you *carry the scanner around*, every point is relative to a *different* place and a *different* facing direction. To put them in one map you must know, for every point:

| Question | What answers it in this program |
|---|---|
| **When** was this point measured? | The LiDAR's own timestamp plus the firing schedule (`timesync.c`, `packets.c`) |
| **Which way** was the scanner facing? | The IMU (gyroscope + gravity), `imu.c` |
| **Where** was the scanner standing? | Matching the new scan against the map built so far (`icp.c`, `mapper.c`) |

The IMU is great at "which way" over short times but useless for "where" (adding up acceleration twice drifts away within seconds; you saw this in your viewer). The LiDAR is great at "where" because walls do not move. So the program uses each sensor for what it is good at. This idea is called **sensor fusion**.

---

## What changed from Python to C

The Python program leaned on four libraries. Each one is now a small piece of C that you can read. This table is the reason there are more files here than in the Python version:

| Python used | What it did | In C it is | Doc |
|---|---|---|---|
| `struct`, `int.from_bytes`, numpy slicing | decode packet bytes | shifts and masks in `packets.c` | 03 |
| numpy arrays | N×3 point arrays | `Vec3` structs and `malloc`'d arrays | 04 |
| `scipy.Rotation` | rotations, quaternions, Slerp | `slam_math.c` | 04 |
| `np.linalg.solve`, `eigh` | 6×6 solve, 3×3 eigenvectors | `lin_solve`, `sym3_eigen` in `slam_math.c` | 04 |
| Open3D `voxel_down_sample` | thin a point cloud | the `VoxelGrid` hash table, `pointcloud.c` | 04 |
| `scipy.cKDTree` | nearest-neighbour search | `kdtree.c` | 04 |
| Open3D `estimate_normals` | surface normals | `estimate_normal` in `icp.c` | 06 |
| `laspy`, Open3D writers | save LAS / PLY | `output.c` | 07 |
| `threading`, `queue`, `socket` | threads and UDP | `platform.c`, `rxqueue.c` | 07 |

Two design differences are worth knowing before you read the code:

- **The map is a voxel hash grid that is updated in place.** Python re-thinned the *entire* map after every scan. C keeps a running sum and count per 10 cm cube, so adding a scan costs time proportional to the new points only. The result is the same idea (one averaged point per cube) but slightly more accurate, because each cube holds the true average of everything seen in it.
- **Memory is managed by hand.** Every `malloc` has a matching `free`, and who owns what is documented in the headers. Section "C ideas" below and chapter 02 (section 4) explain the rules we follow.

---

## Reading order

| File | Teaches | Doc |
|---|---|---|
| `src/packets.c` | binary packets, endianness, sign extension, fixed-point, spherical geometry | 03 |
| `src/timesync.c` | two unsynchronised clocks, network jitter, counter wrap-around | 03 |
| `src/recording.c` | a tiny binary file format | 03 |
| `src/slam_math.c` | vectors, rotation matrices, quaternions, Slerp, a linear solver | 04 |
| `src/pointcloud.c` | growable arrays, a hash table (voxel grid) | 04 |
| `src/kdtree.c` | spatial search trees, quickselect | 04 |
| `src/imu.c` | gyro integration, drift, complementary filter | 05 |
| `src/icp.c` | least squares, point-to-plane ICP, priors, robust weights, normals | 06 |
| `src/mapper.c` | prediction, motion compensation (deskew), map management | 06 |
| `src/pipeline.c`, `src/mobile_scan.c`, `src/rxqueue.c`, `src/platform.c`, `src/output.c` | threads, queues, glue, file output | 07 |
| `tests/sim.c`, `tests/test_main.c` | how I tested without hardware | 07 |

---

## Vocabulary you will see everywhere

**Coordinate frame.** A choice of origin and three axes. "A point at (1,0,0)" means nothing until you say *relative to what*. We use three frames:

- **lidar frame**: attached to the VLP-16 body, as the sensor reports.
- **base frame**: attached to the scanner's non-spinning base. z points up the motor axis. The motor spins the lidar relative to this.
- **map frame**: fixed in the world. It is defined as "the base frame at the very first scan, tilted so z is exactly up".

**Pose.** Where a frame is and which way it faces *relative to another frame*. In C it is a struct holding a 3×3 matrix and a 3-vector:

```c
typedef struct { Mat3 R; Vec3 t; } Pose;   /* p_out = R*p + t */
```

A `Pose` maps a point from the base frame to the map frame: `p_map = R * p_base + t`. That is exactly what `pose_apply` computes, and it is the line inside `add_to_map`.

**Rotation representations.** The same rotation can be written as a 3×3 matrix (`Mat3`), as a **rotation vector** (a direction = axis, a length = angle in radians), or as a **quaternion** (`Quat`, 4 numbers). `slam_math.c` converts between them. We use the rotation vector for *small* rotations (angular velocity × time is naturally a rotation vector), quaternions where we store and interpolate orientations (the IMU history), and matrices where we rotate many points (the poses).

**Point cloud / voxel.** A point cloud is just an array of `Vec3`. A *voxel* is a small cube; "voxel downsampling" keeps one averaged point per cube, which thins out dense data and removes duplicates.

**Surface normal.** An arrow of length 1 sticking straight out of a surface. A wall's normal points across the room.

**ICP (Iterative Closest Point).** "Slide and rotate this new scan until it lies on top of the old map." Explained properly in doc 06.

---

## C ideas this project leans on

These are the C ideas the project depends on. Chapters 01 and 02 teach every one of them from scratch, and each is shown again, in context, in a "C lesson" box where it first appears in the code.

| Idea | Where it shows up |
|---|---|
| **Fixed-width integers** (`uint8_t`, `int32_t`, `uint64_t`) so a number has the same size on every CPU | `packets.c`, `recording.c` |
| **Header (`.h`) and source (`.c`) files**: the header declares what a module offers; the source implements it | every module |
| **`struct`** as a bundle of fields, passed by value (small ones) or by pointer (large ones) | `Vec3`, `Pose`, `Mapper` |
| **Pointers and `const`**: `const Vec3 *pts` means "I will read these points but never change them" | every function that takes an array |
| **`malloc` / `free` and ownership**: every block of memory has exactly one owner responsible for freeing it | `pointcloud.c`, `mapper.c`, `icp.c` |
| **`static`** on a function: private to its `.c` file | helpers such as `on_lidar` |
| **`static inline`** on a tiny function in a header: the compiler pastes it into the caller, no call overhead | `v3_add`, `mat3_apply` |
| **Bit shifts and masks** to assemble numbers from bytes | `packets.c` |
| **`memcpy` to reinterpret bits** (the legal way to turn 4 bytes into a `float`) | `rd_f32` |
| **Opaque types**: the header declares `struct Recorder;` and hides its fields | `recording.h` |
| **Function pointers** as callbacks (`LogFn`, thread entry points) | `pipeline.h`, `platform.h` |
| **Ring buffer** (a fixed array used as a queue) | `rxqueue.c`, `pipeline.c`, `imu.c` |
| **Mutex and condition variable** for threads | `rxqueue.c` |
| **Atomic flag and signal handler** for clean shutdown | `mobile_scan.c` |
| **Hash table with open addressing** | `pointcloud.c` |

---

## Embedded-systems concepts this project touches

| Concept | Where |
|---|---|
| Little-endian multi-byte integers | `packets.c` (`low + high * 256`, written with shifts) |
| Sign extension of a 24-bit value | `packets.c` (motor angle) |
| Q14 fixed-point numbers | `packets.c` (motor angle / 16384) |
| Packed binary structs, no padding | the IMU packet, decoded field by field |
| Timestamps and counter wrap | `timesync.c` |
| Two unsynchronised clocks | `timesync.c` |
| Network jitter, UDP packet loss | `timesync.c`, `mobile_scan.c`, `rxqueue.c` |
| Sensor calibration (bias) at start-up | `imu.c` |
| Sensor fusion (complementary filter) | `imu.c` |
| Integration drift | `imu.c`, doc 00 above |
| Ring/history buffer with bounded memory | `imu.c` (`history_cap`), `rxqueue.c` |
| Producer-consumer with threads and a queue | `mobile_scan.c`, `rxqueue.c` |
| Record and replay for repeatable debugging | `recording.c` |
| Simulation as a test substitute for hardware | `tests/sim.c` |

---

## Building and running

On the Pi (needs only `gcc` and `make`; no libraries to install):

```
cd mobile_slam_c
make                     # builds build/mobile_scan
make test                # 145 checks, including a full simulated scan
./build/mobile_scan --lidar-port 9000 --imu-port 5005 --record walk.rec
```

Hold the scanner still while the IMU calibrates, then move it. Press Ctrl+C to stop and save. To re-run the same walk with different settings:

```
./build/mobile_scan --replay walk.rec --out-dir out
```

The files in `out/` are `map.las` and `map.ply` (the point cloud) and `trajectory.tum` (the path).
