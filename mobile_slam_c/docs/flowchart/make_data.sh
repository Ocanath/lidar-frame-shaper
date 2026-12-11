#!/bin/sh
# Regenerate the data behind docs/pdf/09_flowchart_and_data.pdf, then rebuild the PDF.
# Run from the mobile_slam_c folder. Needs gcc (on Windows use `python -m ziglang cc ... -lws2_32`),
# and: pip install matplotlib numpy scipy markdown
set -e
CORE="src/slam_math.c src/pointcloud.c src/kdtree.c src/packets.c src/timesync.c src/imu.c src/icp.c src/mapper.c src/pipeline.c src/recording.c src/output.c src/platform.c src/rxqueue.c"
mkdir -p build docs/flowchart/data
gcc -std=c11 -O2 -Isrc -Itests $CORE tests/sim.c tests/sim_gen.c -o build/sim_gen -lm -lpthread
gcc -std=c11 -O2 -Isrc -Itests $CORE tests/sim.c docs/flowchart/dump_stages.c -o build/dump_stages -lm -lpthread
./build/sim_gen docs/flowchart/data/sim.rec 14
./build/dump_stages docs/flowchart/data/sim.rec docs/flowchart/data
python3 docs/flowchart/build_flowchart.py
python3 docs/flowchart/build_codemap.py
