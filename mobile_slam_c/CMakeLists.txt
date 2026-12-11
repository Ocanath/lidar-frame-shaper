cmake_minimum_required(VERSION 3.16)
project(mobile_slam_c C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(MSVC)
  add_compile_options(/W3 /D_CRT_SECURE_NO_WARNINGS /experimental:c11atomics)
else()
  add_compile_options(-Wall -Wextra)
endif()

# Everything except the programs' main() functions: one library, linked into every program.
add_library(slam_core STATIC
  src/slam_math.c src/pointcloud.c src/kdtree.c src/packets.c src/timesync.c src/imu.c
  src/icp.c src/mapper.c src/pipeline.c src/recording.c src/output.c src/platform.c src/rxqueue.c
  src/laz.c src/live.c src/buttons.c src/panel.c src/gpio.c src/device.c)
target_include_directories(slam_core PUBLIC src)

find_package(Threads REQUIRED)
if(NOT MSVC)
  target_link_libraries(slam_core PUBLIC m Threads::Threads)
endif()
if(WIN32)
  target_link_libraries(slam_core PUBLIC ws2_32)
endif()

add_executable(mobile_scan src/mobile_scan.c)
target_link_libraries(mobile_scan slam_core)

# Test tools (the simulator, its UDP replayer, and the test runner)
add_library(slam_sim STATIC tests/sim.c)
target_link_libraries(slam_sim PUBLIC slam_core)
target_include_directories(slam_sim PUBLIC tests)

add_executable(slam_tests tests/test_main.c)
target_link_libraries(slam_tests slam_sim)
add_executable(sim_gen tests/sim_gen.c)
target_link_libraries(sim_gen slam_sim)
add_executable(gpio_test tests/gpio_test.c)
target_link_libraries(gpio_test slam_core)
add_executable(laz_dump tests/laz_dump.c)
target_link_libraries(laz_dump slam_core)
add_executable(udp_sender tests/udp_sender.c)
target_link_libraries(udp_sender slam_core)

enable_testing()
add_test(NAME slam_tests COMMAND slam_tests)
