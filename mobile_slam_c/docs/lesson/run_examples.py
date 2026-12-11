#!/usr/bin/env python3
"""
Compile and run every program in lesson/examples and lesson/solutions, and save what they print.

    python docs/lesson/run_examples.py

Two compilers are used on this Windows PC:
  * MinGW gcc (-std=c11 -Wall -Wextra -Werror): strict warnings, the same flags the Pi will use.
  * MSVC x64: 64-bit, so sizeof() results match a 64-bit Raspberry Pi OS. These outputs are the
    ones that go into the PDF (lesson/out/<name>.txt).
Programs that need threads build only with MSVC here (this MinGW has no pthread.h); on the Pi use
the gcc command in each file's header comment.
"""
import glob
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SRC = os.path.join(ROOT, "src")
OUT = os.path.join(HERE, "out")
TMP = os.path.join(os.environ.get("TEMP", HERE), "lesson_build")
VCVARS = glob.glob(r"C:\Program Files\Microsoft Visual Studio\*\*\VC\Auxiliary\Build\vcvars64.bat")

# program -> extra project sources it links (relative to src/)
NEEDS = {
    "L4a_debounce_trace": ["buttons.c"], "L4b_led_table": ["buttons.c"],
    "L6_threads": ["platform.c"], "L7_clock_wrap": ["timesync.c"],
    "L8_decode_packet": ["packets.c", "slam_math.c"],
    "hw7_test_chord": ["buttons.c"],
}
NO_GCC = {"L6_threads"}                                # needs threads
EXPECT_DIFF = {"L3_ring", "hw6_sizes", "L6_threads"}   # 32-bit gcc vs 64-bit MSVC, or timing-dependent


def run(cmd):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=120)


def build_gcc(name, path, extra):
    exe = os.path.join(TMP, name + "_gcc.exe")
    cmd = ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", SRC, path]
    cmd += [os.path.join(SRC, s) for s in extra] + ["-lm", "-o", exe]
    r = run(cmd)
    return exe if r.returncode == 0 else (None, r.stderr)


def build_msvc(name, path, extra):
    exe = os.path.join(TMP, name + "_msvc.exe")
    srcs = " ".join('"%s"' % os.path.join(SRC, s) for s in extra)
    bat = os.path.join(TMP, name + ".bat")
    lines = [
        "@echo off",
        'call "%s" >nul 2>nul' % VCVARS[0],
        'cl /nologo /std:c11 /experimental:c11atomics /W3 /D_CRT_SECURE_NO_WARNINGS /I "%s" "%s" %s ws2_32.lib /Fe:"%s" /Fo:"%s\\\\"'
        % (SRC, path, srcs, exe, TMP),
    ]
    with open(bat, "w", newline="") as f:
        f.write("\r\n".join(lines) + "\r\n")
    r = run(["cmd", "/c", bat])
    bad = r.returncode != 0 or re.search(r"warning C|error C|fatal error", r.stdout)
    return (None, r.stdout + r.stderr) if bad else exe


def main():
    if not VCVARS:
        sys.exit("Visual Studio vcvars64.bat not found")
    shutil.rmtree(TMP, ignore_errors=True)
    os.makedirs(TMP)
    os.makedirs(OUT, exist_ok=True)
    files = sorted(glob.glob(os.path.join(HERE, "examples", "*.c")) + glob.glob(os.path.join(HERE, "solutions", "*.c")))
    failures = 0
    for path in files:
        name = os.path.splitext(os.path.basename(path))[0]
        extra = NEEDS.get(name, [])
        status = []
        gcc_out = None
        if name not in NO_GCC:
            g = build_gcc(name, path, extra)
            if isinstance(g, tuple):
                status.append("GCC BUILD FAILED")
                failures += 1
                print(g[1])
            else:
                gcc_out = run([g]).stdout
                status.append("gcc -Werror ok")
        m = build_msvc(name, path, extra)
        if isinstance(m, tuple):
            status.append("MSVC BUILD FAILED")
            failures += 1
            print(m[1])
            print(name + ": " + ", ".join(status))
            continue
        r = run([m])
        if r.returncode != 0:
            status.append("exit code %d" % r.returncode)
            failures += 1
        with open(os.path.join(OUT, name + ".txt"), "w", encoding="utf-8", newline="\n") as f:
            f.write(r.stdout.replace("\r\n", "\n"))
        status.append("msvc x64 ran")
        if gcc_out is not None:
            same = gcc_out.replace("\r\n", "\n") == r.stdout.replace("\r\n", "\n")
            if same:
                status.append("outputs identical")
            elif name in EXPECT_DIFF:
                status.append("outputs differ (expected: 32-bit gcc vs 64-bit)")
            else:
                status.append("OUTPUTS DIFFER")
                failures += 1
        print(name + ": " + ", ".join(status))
    print("FAILURES:", failures)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
