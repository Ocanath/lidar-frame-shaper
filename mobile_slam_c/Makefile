# mobile_slam_c - build with:  make          (program)
#                              make test     (unit + end-to-end tests)
#                              make sim      (simulator tools)
#                              make tools    (gpio_test wiring check, laz_dump LAZ test writer)
# Works with gcc or clang on the Raspberry Pi (and on Linux/macOS PCs). Override the compiler with CC=clang.
CC      ?= gcc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra
# Optional: `make NATIVE=1` adds -march=native, letting the compiler use every instruction your CPU
# has. Only use it when you build ON the machine that will run the program (some older Pi
# toolchains reject the flag on 64-bit ARM, which is why it is off by default).
ifdef NATIVE
CFLAGS  += -march=native
endif
LDLIBS  = -lm -lpthread

CORE = src/slam_math.c src/pointcloud.c src/kdtree.c src/packets.c src/timesync.c src/imu.c \
       src/icp.c src/mapper.c src/pipeline.c src/recording.c src/output.c src/platform.c src/rxqueue.c \
       src/laz.c src/live.c src/buttons.c src/panel.c src/gpio.c src/device.c
TESTSRC = tests/sim.c

all: build/mobile_scan

build:
	mkdir -p build

build/mobile_scan: $(CORE) src/mobile_scan.c src/*.h | build
	$(CC) $(CFLAGS) -Isrc $(CORE) src/mobile_scan.c -o $@ $(LDLIBS)

build/slam_tests: $(CORE) tests/test_main.c $(TESTSRC) tests/sim.h src/*.h | build
	$(CC) $(CFLAGS) -Isrc -Itests $(CORE) tests/test_main.c $(TESTSRC) -o $@ $(LDLIBS)

build/sim_gen: $(CORE) tests/sim_gen.c $(TESTSRC) tests/sim.h src/*.h | build
	$(CC) $(CFLAGS) -Isrc -Itests $(CORE) tests/sim_gen.c $(TESTSRC) -o $@ $(LDLIBS)

build/udp_sender: $(CORE) tests/udp_sender.c src/*.h | build
	$(CC) $(CFLAGS) -Isrc $(CORE) tests/udp_sender.c -o $@ $(LDLIBS)

build/gpio_test: $(CORE) tests/gpio_test.c src/*.h | build
	$(CC) $(CFLAGS) -Isrc $(CORE) tests/gpio_test.c -o $@ $(LDLIBS)

build/laz_dump: $(CORE) tests/laz_dump.c src/*.h | build
	$(CC) $(CFLAGS) -Isrc $(CORE) tests/laz_dump.c -o $@ $(LDLIBS)

build/imu_check: src/slam_math.c src/packets.c src/platform.c tests/imu_check.c src/*.h | build
	$(CC) $(CFLAGS) -Isrc src/slam_math.c src/packets.c src/platform.c tests/imu_check.c -o $@ $(LDLIBS)

sim: build/sim_gen build/udp_sender

tools: build/gpio_test build/laz_dump build/imu_check

test: build/slam_tests
	cd build && ./slam_tests

clean:
	rm -rf build

.PHONY: all sim tools test clean
