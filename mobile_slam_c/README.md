# mobile_slam_c: LiDAR + IMU mobile scanning, in C, for the Raspberry Pi

Builds a 3D map while the scanner is being moved, by combining

- the **LiDAR frame stream** from `lidar-frame-shaper` (modified VLP-16 packets that already carry the motor angle), and
- the **IMU stream** from `rpi_driver` (`bmi088_test`).

This is a C rewrite of the Python `mobile_slam` program, so it can run **on the Pi** beside the other two programs. It has **no dependencies**: only a C11 compiler and `make` (or CMake). The maths, the KD-tree, the voxel map and the LAS/PLY writers are all in `src/`.

This is LiDAR-inertial *odometry and local mapping*: it tracks the scanner pose scan by scan and accumulates a map. It does **not** do loop closure, so error still accumulates on long trajectories (see Limitations).

```
VLP-16 ──► lidar_frame_parser ──UDP 127.0.0.1:9000──┐
           adds motor angle per block               │
                                                    ├──► mobile_scan   (all on the Pi)
BMI088 ──► bmi088_test ──────────UDP 127.0.0.1:5005─┘     │
                                                          ├─ clock sync (both streams -> local clock)
                                                          ├─ IMU orientation filter (gravity-corrected)
                                                          ├─ scan assembly (0.5 s chunks, motor angle -> base frame)
                                                          ├─ deskew (IMU rotation within the scan)
                                                          ├─ prior-aware point-to-plane ICP vs local map
                                                          └─► map.las / map.ply / trajectory.tum
```

## Stand-alone mode: buttons, no screen, no network (`--device`)

Run `./build/mobile_scan --device` and the scanner is driven entirely by the three buttons on the breakout board. Nothing needs Wi-Fi, a PC or a keyboard.

| button | does | notes |
|---|---|---|
| **1** | start recording | makes a new folder; ignored if already recording |
| **2** | stop recording | saves the map, then returns to ready |
| **3** | SLAM on / off | **on** = mobile mode (the pose follows the scanner). **off** = fixed mode (scanner on a tripod; every scan goes in at the same pose). Works before or during a recording; the map is kept and continues in the new mode |
| **1+2+3 held ~3 s** | shut the Pi down | stops and saves any recording first, then powers off. Releasing early does nothing, and the three buttons landing a few milliseconds apart does not trigger start/stop/toggle on the way |

A click is registered when you **release** the button (that is how the shutdown gesture is told apart from single clicks).

**LEDs** (LED 1 beside the Start button, and so on):

| LED | pattern | meaning |
|---|---|---|
| 2 | solid | stopped, ready |
| 1 | slow blink | recording has started but is not mapping yet: waiting for the IMU / start-up phase. **Hold the scanner still** (SLAM on) |
| 1 | solid | recording and mapping normally |
| 1 | fast flicker | recording but trouble: no LiDAR data for 3 s, or SLAM is rejecting scans (`LOST`). Also flashes briefly if a start was refused (disk full) |
| 2 | blinking | saving a file, **do not cut the power** |
| 3 | solid | SLAM on (mobile mode); off = fixed mode |
| all | flashing, faster as you hold | the shutdown hold is under way |
| all | one at a time, chasing | shutting down |

### What gets saved

Each recording is its own folder, `<data-dir>/scan_YYYYMMDD_HHMMSS/` (default `~/scans`; use `--data-dir /path/to/your/drive`):

```
map.laz          the map. Opens in YellowScan CloudStation, CloudCompare, QGIS. Rewritten (atomically) every 60 s and at stop.
trajectory.tum   the scanner path
raw.rec          every LiDAR + IMU packet as received, flushed to disk every second. Re-run the mapping later with
                 ./build/mobile_scan --replay raw.rec --out-dir out --voxel 0.1 ...      (turn off with --no-raw)
session.log      what happened and when (button presses, status once a second, errors)
```

If the power is cut mid-recording (kill switch instead of the buttons), the newest `map.laz` is at most 60 s old and `raw.rec` is at most about 1 s short, so nothing is lost that `--replay` cannot rebuild. Use the shutdown gesture when you can: it is the only way to get the final file.

The map is stored at 5 cm resolution in device mode (`--map-voxel`; the normal tool uses 10 cm). Each stored point costs roughly 80-160 bytes of RAM, so a 4 M-point map needs about 0.5 GB; lower the resolution for very long outdoor runs.

The coordinates are metres in the scanner's start frame (z up, gravity-levelled from the IMU), not georeferenced. LAZ is written by `src/laz.c` with no library; the points are x, y, z only (no intensity, time or colour).

**Disk safety:** recording refuses to start below `--min-free-mb` (default 300 MB) and stops itself if the disk fills during a run. `raw.rec` grows by about 1 MB/s.

### Fixed vs mobile, and one thing to know

- **SLAM on** needs the start-up phase: hold still until LED 1 stops blinking (about 27 s at the parser's default 1 RPM motor; far less at higher RPM, see "Motor speed").
- **SLAM off** needs only the IMU to calibrate (about 1 s) and the scanner must not move; if it does, the map smears.
- **Turning SLAM back on after moving the scanner does not work.** There is no re-localisation: tracking resumes from the pose where SLAM was switched off, and if the scanner has moved more than about 0.5 m or turned more than 5 degrees since, scans are rejected (LED 1 flickers, `LOST`) and it does not recover. Switch SLAM off only while the scanner stays put, and back on before you pick it up. (Seen in the simulator: moving the scanner while SLAM was off, then switching on, stayed LOST.) Stop and start a new recording instead.

### First-time setup on the Pi

1. **Build and wiring check.** `sudo apt install build-essential`, then `make && make tools`, then `./build/gpio_test`. It lights LED 1, 2, 3 in turn, then lights each LED while its button is held. **Do this before anything else**: the GPIO layer has not been run on real hardware (see below).
2. **Start the parser and IMU at boot too.** The parser's existing service is in `lidar-frame-shaper/services/` (it needs `sudo loginctl enable-linger $USER` to start without a login). On its web page (`http://<pi-ip>:1050`) set the forwarder to `127.0.0.1` port `9000` once (it remembers; a PC address from earlier would send the data to the wrong place). For the IMU, `services/imu_stream.service` is a template (see step 3).
3. **Install the scanner service:** `bash services/install.sh --imu /home/<you>/rpi_driver/build/bmi088_test --data /path/to/drive/scans` (omit `--imu` if you start the IMU another way). It writes the systemd unit(s), enables them and adds you to the `gpio` group. Reboot.
4. Watch it with `journalctl -u mobile_scan -f` (over SSH, when you have a network).
5. For mobile mapping, raise the parser's motor RPM (see "Motor speed"). The device program does not change the motor.

### Check the wiring first: the LEDs have no resistors on the board

From `breakoutboard.kicad_sch`, each LED goes straight from a GPIO pin to ground; there is no series resistor on the breakout board (the only parts are the switches, the LEDs, the BMI088 and two 100 nF capacitors). If the LEDs in your buttons do not have a resistor built in or in the cable, add one (about 330 ohm gives roughly 4 mA from 3.3 V) or the GPIO pin and the LED can be damaged. Likewise, if illuminated buttons are rated for 5/12 V they will be dim.

Pin map, derived from the exported netlist (header pin = physical pin of the 40-pin connector, confirmed against the SPI pins 19/21/23):

| function | wire colour | header pin | GPIO (BCM) |
|---|---|---|---|
| button 1 | black | 3 | 2 |
| button 2 | white | 11 | 17 |
| button 3 | yellow | 29 | 5 |
| LED 1 | green | 5 | 3 |
| LED 2 | blue | 13 | 27 |
| LED 3 | red | 31 | 6 |

The schematic's net labels are inconsistent: the blue LED's net is called `BLUEWIRESWITCH1`, but its component says `bluewire_switch2`. Going by elimination (green = button 1, red = button 3) it is LED 2, so LED 2 = blue. If your panel disagrees, swap with `--gpio-pins B1 B2 B3 L1 L2 L3`. GPIO 2 and 3 are the I2C pins: if I2C is enabled in `raspi-config` the pins are busy and the program says so; turn I2C off (the IMU is on SPI).

The buttons are illuminated (switch and LED in one housing, four terminals each). The full wiring reference, with a diagram, the LED-resistor checks and a pre-power header check, is in [`docs/14_button_led_wiring.md`](docs/14_button_led_wiring.md) (PDF: `docs/pdf/14_button_led_wiring.pdf`).

### Testing without hardware

The scripted fake panel runs the real button/LED logic and prints the LED changes, so you can try everything on a PC or the Pi without buttons. In one terminal start the scanner, in another replay a simulated walk:

```
./build/sim_gen sim.rec 14
./build/mobile_scan --device --data-dir out --sim-buttons "1@1,3@9,3@13,2@19,S@22" --dry-run-shutdown
./build/udp_sender sim.rec          # start this about 3 s after the line above
```

`1@1` = click button 1 at t = 1 s, `S@22` = hold all three at t = 22 s. `--dry-run-shutdown` prints instead of powering off (**without it, a real `S` gesture runs `systemctl poweroff` on Linux**). `--autostart --no-panel` records with no buttons at all.

### What has and has not been tested

- Tested (PC, MSVC build): the LAZ writer, decoded with `laspy` + `lazrs` (an independent decoder) for 44 combinations of size (1 point up to 250 000, around the 50 000-point chunk boundary) and pattern, every coordinate identical (`python tests/verify_laz.py build/laz_dump`); the button debounce / chord / shutdown logic and LED patterns; SLAM on/off and mid-run switching on the simulated room; and a full device-mode run against the simulator over UDP (start, SLAM toggles, stop, saved `map.laz` that decodes and whose extent matches the existing end-to-end test, shutdown gesture in dry-run). 616 checks in `make test`.
- **Not tested: anything on a Raspberry Pi.** The GPIO code (`src/gpio.c`, Linux GPIO v2 ioctl interface), the systemd service, the poweroff call, the Makefile and the Linux build of the new files could not be run or compiled here. `tests/gpio_test.c` exists to check the first of those in a minute.
- Not tested: whether `map.laz` opens in YellowScan CloudStation itself (it uses the same layout LAStools/LASzip write: LAS 1.2, point format 0, LASzip 2.2 chunked, 50 000-point chunks). Only the independent open-source decoder above has been tried. If CloudStation rejects it, tell me the message.
- Not measured: speed on a Pi (autosave time grows with map size; on this PC the LAZ writer does about 3 million points per second).

## Build

On the Pi:

```bash
sudo apt install build-essential        # gcc and make, if you do not have them
cd mobile_slam_c
make                                    # builds build/mobile_scan
make test                               # 616 checks, including a full simulated scan (about 4 s)
```

`make NATIVE=1` adds `-march=native` (faster code tuned to that exact CPU; only use it when building on the machine that will run the program). CMake works too: `cmake -S . -B build && cmake --build build`. It also builds with Visual Studio on Windows.

To copy the folder from your PC: `scp -r mobile_slam_c <user>@<pi-ip>:~/`.

## Running it live

1. **Start the mapper first**, so it is already listening (packets sent before that are lost):
   ```
   ./build/mobile_scan --record walk.rec
   ```
2. **Tell the frame parser where to send data.** Open its web page (`http://<pi-ip>`), set the UDP forwarder IP to `127.0.0.1` and port `9000`. Run the parser's motor at a **higher RPM than the 1 RPM default** (see "Motor speed").
3. **Start the IMU stream** (from the `rpi_driver` folder): `sudo ./build/bmi088_test 127.0.0.1 5005`
4. **Hold the scanner completely still** until the status line stops saying `INITIALIZING`. Two things happen here: the IMU calibrates (about 1 s) and the motor sweeps ~180 degrees so the map contains all the vertical planes.
5. **Move the scanner.** Status prints once a second: scans processed, position, yaw, match quality (`fit`), and `LOST` / `!! N scans rejected` if registration is failing.
6. **Ctrl+C** to stop. Files are saved to `scan_output/` (also autosaved every 30 s).

If both programs are on the Pi, the OpenGL viewer on your PC will no longer receive the LiDAR stream, because a UDP stream has one destination. Use `--lidar-port` to listen on another port if you want to point the forwarder somewhere else.

View the result by copying `scan_output/` to your PC and opening `map.laz`, `map.las` or `map.ply` in CloudCompare, or `python view_map.py scan_output` from the Python project (it reads `map.ply`). `trajectory.tum` works with the `evo` trajectory tools.

## Replay (tune without re-walking)

`--record file.rec` saves the exact datagrams and arrival times. Replay as fast as the machine allows:

```
./build/mobile_scan --replay walk.rec --out-dir out --scan-period 0.3 --voxel 0.1
```

The recording format is identical to the Python program's, so a recording from either one works in both.

## Testing without hardware

```
make test            # unit tests + a full simulated scan
make sim             # also builds build/sim_gen and build/udp_sender
./build/sim_gen sim.rec 14                       # write a simulated recording (14 s)
./build/mobile_scan --replay sim.rec             # map it
```

To exercise the live (network) path with no sensors, run `./build/mobile_scan` in one terminal and `./build/udp_sender sim.rec` in another; it replays the recording over UDP in real time.

`tests/sim.c` is a simulated scanner: it ray-casts a furnished room from a moving, rotating platform with a spinning motor, and emits datagrams in the real wire formats, with separate device clocks, an hourly timestamp wrap, network jitter, IMU noise and gyro bias. Results on the 14 s simulated run (2.07 m of travel, 25 scans), measured with this C program:

| configuration | position error RMS / max | yaw error max |
|---|---|---|
| full pipeline | 0.9 cm / 2.3 cm | 0.23 deg |
| without deskew (`--no-deskew`) | 5.7 cm / 14.8 cm | 1.48 deg |
| LiDAR only (`--no-imu`) | 5.5 cm / 13.0 cm | 0.97 deg |
| without tilt correction (`--tilt-gain 0`) | 0.9 cm / 2.3 cm | 0.23 deg |

Tilt correction made no measurable difference in a 14 s run; it exists for long runs where tilt would otherwise drift, which the short simulation does not exercise.

**These numbers come from the simulator only. Nothing here has been run on the real scanner, and the program has not been run on a Raspberry Pi.** It was built, tested and profiled on a Windows PC; the Pi build was compile-checked (64-bit and 32-bit ARM, warnings as errors) but not executed.

## How the C port was checked

- **Against the Python version:** the same recording through both programs. Timestamps agree to 0.5 microseconds, positions to 1.1 cm RMS (largest 1.7 cm), rotations to 0.16 degrees. Both are within about 1 cm RMS of the simulator's ground truth (C: 1.0 cm, Python: 1.3 cm).
- **Unit tests:** 145 checks in 20 tests (`make test`), including the KD-tree against brute force and ICP recovering a known pose to 1 mm.
- **Memory and undefined behaviour:** the whole test suite runs clean under UBSan and under MSVC's AddressSanitizer.
- **Files:** the LAS and PLY files written by `output.c` were opened with `laspy` and Open3D and match to 0.5 mm.
- **Live mode:** replayed 11,949 simulated datagrams over loopback UDP in real time; all arrived and the final pose matched the replay run.
- **Build files:** the CMake build was tested (with Visual Studio, all targets, all tests pass). The `Makefile` could **not** be run on the development PC because it has no `make`; I checked its syntax and that the compiler commands it contains work. If `make` misbehaves on the Pi, use the CMake commands above, or tell me what it printed.

## Speed

On the Windows PC used for development, a 30 s simulated walk replays in 4.4 s (about 7x real time, 77 ms per 0.5 s scan). The cost is dominated by rebuilding the ICP target with its surface normals (about a third), then the ICP iterations. **The speed on a Pi has not been measured.** A Pi 4 core is several times slower, and `lidar_frame_parser` and `bmi088_test` share its CPU. If `mobile_scan` falls behind (the `dropped` counter in the status line rises), try `--voxel 0.25`, `--target-radius 8`, or `--scan-period 1.0`, and build with `make NATIVE=1`.

## Motor speed

The VLP-16 scans a 360 degree fan in a *vertical plane*; the motor turns that plane slowly about the vertical axis. At any instant, and in an early map, translation along the direction perpendicular to that plane is barely constrained. Scan matching only works well once the map holds planes from many motor angles, hence the start-up phase (`INITIALIZING`), which waits for 90% of a 180 degree sweep.

At the parser's default of 1 RPM (6 deg/s) that start-up takes about 27 s, and a 0.5 s scan covers only 3 degrees of motor rotation. For mobile scanning, raise the motor RPM (the simulation uses 60 deg/s = 10 RPM; start-up takes about 3 s).

## Parameters worth knowing

Run `./build/mobile_scan --help` for the full list.

| flag | meaning |
|---|---|
| `--dist-unit` | metres per LiDAR distance count. Default `0.002` (VLP-16 manual: 2 mm). The old viewer/parser code uses `0.01`. If maps come out 5x too big or small, this is why. |
| `--imu-rpy-deg R P Y` | rotation from IMU axes to scanner base axes (default none: assumes the IMU axes match the base axes). |
| `--imu-time-offset` | seconds to add to IMU timestamps if the IMU appears to lag or lead the LiDAR. |
| `--scan-period` | seconds of LiDAR registered at once (default 0.5). Longer gives more geometry per match but more motion inside the scan. |
| `--voxel`, `--map-voxel` | registration and stored-map resolution (m). |
| `--target-radius` | how much of the map (metres around the scanner) is matched against. |
| `--min-range` | drops returns closer than this (0.8 m) to ignore the scanner body. |
| `--no-imu`, `--no-deskew` | ablation switches. |

## Limitations

- **No loop closure.** This is odometry plus local mapping. Drift is much smaller than IMU-only, but it accumulates over long runs and the map will not snap shut when you return to the start. Adding pose-graph loop closure is the natural next step.
- **Start-up needs the scanner held still** (see above), and it slows the useful scan rate to the motor speed.
- **Long featureless corridors** can still be ambiguous along their length; the constant-velocity prior carries through but can drift.
- **Assumes the IMU is rigidly mounted on the non-spinning base** and that the LiDAR's optical centre is at the base origin (the viewer makes the same assumption; there is no lever-arm term).
- **Moves of constant velocity look still to the IMU**, so the start-up phase relies on you actually holding still.
- Things the simulator cannot validate and you should check on the first real run: the distance unit, IMU axis orientation, the sign and scale of the motor angle, and the offset between the two clocks. A quick check: scan a static room, then rotate the scanner by hand and see whether the map stays rigid (walls straight, no double images).

## Things I noticed in the existing code (not changed)

- `lidar-frame-shaper/src/lidar.cpp`: `BLOCK_INTERVAL_US = 110592` is used as microseconds, but the comment (and the sensor timing) say 110.592 us. As written, blocks 1-11 of each packet look up the motor angle up to ~1.2 s in the future, which clamps to the newest sample. At the default slow motor speed the effect is small; it grows with motor speed.
- `lidar.cpp` and the viewer convert distance with `0.01` per count; the VLP-16 manual specifies 2 mm. I could not open the manual PDF here to double-check, so this program defaults to 2 mm and exposes `--dist-unit`.

## Learning the code

`docs/` is both a line-by-line walkthrough of every module **and a C programming course that assumes you know no C**. Start with `docs/00_overview.md`, then read the two C chapters (`01_c_basics`, `02_c_pointers_and_memory`), then the source walkthroughs `03` to `07`, which are interleaved with green "C lesson" boxes that teach each language feature where it first appears. `08_c_cheatsheet` is a one-page reference. Chapters `11_standalone_device` (buttons, LEDs, GPIO, recording sessions) and `12_laz_writer` (how LAZ compression works, line by line) cover the stand-alone mode. Those two are written as `docs/*.md.in` templates: edit those, then run `python docs/expand_templates.py` (fills in line numbers and code excerpts from `src/`) and `python docs/build_pdfs.py`. Every complete example program is in `docs/examples/` (compile with `gcc -std=c11 -Wall -Wextra file.c -o file -lm`). PDF versions are in `docs/pdf/`; after editing a `.md` file, regenerate them with `python docs/build_pdfs.py` (needs `pip install markdown` and Edge or Chrome).

## Files

```
docs/                 C course + line-by-line walkthrough (.md), examples (docs/examples), PDFs (docs/pdf)
docs/pdf/09_flowchart_and_data.pdf   flow chart + pictures of the data at every stage
docs/pdf/10_code_map.pdf             visual code map: files, call flow, threads, memory, ICP, function index
docs/flowchart/       scripts that generate those two PDFs (make_data.sh rebuilds everything)
src/mobile_scan.c     command line: live / record / replay
src/slam_math.*       vectors, matrices, quaternions, linear solver, eigen-solver
src/pointcloud.*      growable point array, voxel hash grid (also the map)
src/kdtree.*          nearest-neighbour search
src/packets.*         LiDAR and IMU packet decoding, geometry
src/timesync.*        clock synchronisation
src/imu.*             orientation filter with timestamped history
src/icp.*             surface normals, point-to-plane ICP with priors
src/mapper.*          scan assembly, deskew, registration, map
src/pipeline.*        glue: datagrams in, poses and map out
src/recording.*       record / replay file format
src/output.*          LAS, PLY, TUM writers (save_all also writes map.laz)
src/platform.*        threads, mutexes, UDP sockets, clock (POSIX and Windows)
src/rxqueue.*         thread-safe queue between the listener threads and the main thread
src/live.*            the two UDP listener threads + queue (live mode and device mode)
src/laz.*             LAZ writer (LASzip-compatible, no library)
src/device.*          stand-alone scanner: sessions, autosave, shutdown (--device)
src/buttons.*         button debounce / click / chord / hold logic and LED patterns (pure logic)
src/panel.*           front-panel thread; scripted fake panel for testing
src/gpio.*            Raspberry Pi GPIO back end (Linux GPIO v2 character device, no library)
services/             systemd units and install.sh for start-at-power-up
tests/                unit tests, the simulator (sim.c), sim_gen, udp_sender, gpio_test (wiring check), laz_dump + verify_laz.py (LAZ check)
Makefile, CMakeLists.txt
```
