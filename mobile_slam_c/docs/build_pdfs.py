#!/usr/bin/env python3
"""
Build clean PDFs from the markdown docs in this folder.

    python docs/build_pdfs.py

Needs:  pip install markdown      and Microsoft Edge or Google Chrome (used headless to print).
(Run it on a PC; it is only for making the PDFs, not part of the C program.)
Output: docs/pdf/<name>.pdf

The two ASCII-art diagrams (the data flow in 00 and the packet layout in 01) are replaced by
real vector drawings so they stay readable in any font.
"""
import html
import os
import re
import subprocess
import sys

import markdown

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "pdf")
BROWSERS = [
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
]

# ── drawing helpers ──────────────────────────────────────────────────────────
FONT = "Segoe UI, Calibri, Arial, sans-serif"
PALETTE = {  # fill, stroke
    "lidar": ("#dbeafe", "#2563eb"),
    "imu": ("#dcfce7", "#16a34a"),
    "map": ("#fef3c7", "#d97706"),
    "out": ("#ede9fe", "#7c3aed"),
    "net": ("#f1f5f9", "#64748b"),
    "grp": ("#f8fafc", "#94a3b8"),
}


def box(x, y, w, h, lines, kind="net", size=14, bold_first=True):
    fill, stroke = PALETTE[kind]
    out = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="7" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>']
    n = len(lines)
    line_h = size + 3
    y0 = y + h / 2 - (n - 1) * line_h / 2 + size * 0.35
    for i, t in enumerate(lines):
        weight = "600" if (i == 0 and bold_first and n > 1) else "400"
        sz = size if i == 0 else size - 1.5
        out.append(
            f'<text x="{x + w / 2}" y="{y0 + i * line_h}" text-anchor="middle" font-size="{sz}" '
            f'font-weight="{weight}" fill="#0f172a">{html.escape(t)}</text>'
        )
    return "".join(out)


def group(x, y, w, h, title):
    fill, stroke = PALETTE["grp"]
    return (
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{fill}" stroke="{stroke}" '
        f'stroke-width="1.5" stroke-dasharray="6 4"/>'
        f'<text x="{x + 14}" y="{y + 22}" font-size="13" font-weight="700" fill="#334155">{html.escape(title)}</text>'
    )


def arrow(points, dashed=False, color="#475569"):
    d = "M " + " L ".join(f"{px} {py}" for px, py in points)
    dash = ' stroke-dasharray="5 4"' if dashed else ""
    return f'<path d="{d}" fill="none" stroke="{color}" stroke-width="1.8"{dash} marker-end="url(#ah)"/>'


def label(x, y, text, anchor="start", size=13, color="#334155", weight="600"):
    return (f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" font-weight="{weight}" '
            f'fill="{color}">{html.escape(text)}</text>')


def svg(width, height, body, pct=100):
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{pct}%" '
        f'font-family="{FONT}"><defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" '
        f'markerHeight="7" orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 z" fill="#475569"/></marker></defs>'
        f"{body}</svg>"
    )


def flow_diagram() -> str:
    b = [group(14, 8, 692, 164, "Raspberry Pi: the sensor programs (already running)")]
    b.append(group(14, 198, 692, 680, "Raspberry Pi: mobile_scan (this C program)"))   # drawn first so arrows sit on top
    # Pi: two columns
    b.append(box(40, 40, 300, 34, ["VLP-16 LiDAR"], "lidar"))
    b.append(arrow([(190, 74), (190, 92)]))
    b.append(box(40, 92, 300, 56, ["lidar_frame_parser", "adds the motor angle to every block"], "lidar"))
    b.append(box(380, 40, 300, 34, ["BMI088 IMU"], "imu"))
    b.append(arrow([(530, 74), (530, 92)]))
    b.append(box(380, 92, 300, 56, ["bmi088_test", "accel + gyro samples at ~100 Hz"], "imu"))
    # network arrows (cross the gap between the two groups)
    b.append(arrow([(190, 148), (190, 244)]))
    b.append(label(200, 190, "UDP  localhost:9000"))
    b.append(arrow([(530, 148), (530, 244)]))
    b.append(label(540, 190, "UDP  localhost:5005"))

    b.append(box(40, 244, 300, 44, ["Thread A: LiDAR listener", "stamps the arrival time"], "lidar"))
    b.append(box(380, 244, 300, 44, ["Thread B: IMU listener", "stamps the arrival time"], "imu"))
    b.append(arrow([(190, 288), (190, 312)]))
    b.append(arrow([(530, 288), (530, 312)]))
    b.append(box(40, 312, 640, 38, ["rxqueue: one thread-safe queue, datagrams in arrival order"], "net", bold_first=False))
    b.append(arrow([(360, 350), (360, 372)]))
    b.append(box(220, 372, 280, 36, ["pipeline_feed(): route by stream"], "net", bold_first=False))
    b.append(arrow([(360, 408), (360, 420), (190, 420), (190, 436)]))
    b.append(arrow([(360, 420), (530, 420), (530, 436)]))

    left = [
        ["1. decode packet", "384 points + per-point firing time"],
        ["2. clock sync", "LiDAR clock to local clock"],
        ["3. points to base frame", "uses each point's motor angle"],
        ["4. scan assembler", "collects 0.5 s into one Scan"],
    ]
    right = [
        ["1. decode packet", "accel (m/s²) and gyro (deg/s)"],
        ["2. clock sync", "IMU clock to local clock"],
        ["3. imu filter (imu.c)", "gyro + gravity"],
        ["4. orientation history", "answers: which way at time t?"],
    ]
    y = 436
    for i, (l, r) in enumerate(zip(left, right)):
        b.append(box(40, y, 300, 44, l, "lidar"))
        b.append(box(380, y, 300, 44, r, "imu"))
        if i < 3:
            b.append(arrow([(190, y + 44), (190, y + 60)]))
            b.append(arrow([(530, y + 44), (530, y + 60)]))
        y += 60
    # last boxes end at y = 436 + 3*60 + 44 = 660
    b.append(arrow([(190, 660), (190, 696)]))
    b.append(arrow([(530, 660), (530, 696)], dashed=True))
    b.append(label(540, 684, "orientation lookups", size=12, weight="400"))

    # mapper
    b.append(f'<rect x="40" y="696" width="640" height="124" rx="10" fill="{PALETTE["map"][0]}" '
             f'stroke="{PALETTE["map"][1]}" stroke-width="1.5"/>')
    b.append(label(360, 718, "mapper_process()   (mapper.c, icp.c)", anchor="middle", size=13.5, color="#0f172a", weight="700"))
    chips = [
        ["1 Predict", "IMU rotation +", "velocity"],
        ["2 Deskew", "undo motion", "inside the scan"],
        ["3 ICP", "match scan to", "the local map"],
        ["4 Check", "accept or reject", "the match"],
        ["5 Update", "tilt fix, add", "scan to map"],
    ]
    cx = 52
    for i, c in enumerate(chips):
        b.append(f'<rect x="{cx}" y="732" width="118" height="76" rx="7" fill="#fffbeb" stroke="{PALETTE["map"][1]}" stroke-width="1.2"/>')
        b.append(f'<text x="{cx + 59}" y="753" text-anchor="middle" font-size="13.5" font-weight="700" fill="#0f172a">{html.escape(c[0])}</text>')
        for j, t in enumerate(c[1:]):
            b.append(f'<text x="{cx + 59}" y="{773 + j * 16}" text-anchor="middle" font-size="12" fill="#0f172a">{html.escape(t)}</text>')
        if i < 4:
            b.append(arrow([(cx + 118, 770), (cx + 126, 770)]))
        cx += 126
    b.append(arrow([(360, 820), (360, 834)]))
    b.append(box(140, 834, 440, 36, ["map.las    ·    map.ply    ·    trajectory.tum"], "out", bold_first=False))
    return svg(720, 886, "".join(b), pct=80)


def packet_diagram() -> str:
    b = []
    D = "#0f172a"
    b.append(label(20, 18, "Modified packet: 1242 bytes", size=15, weight="700", color=D))
    # top row: 12 blocks + footer
    x0, bw, gap, ytop = 20, 46, 2, 50
    for i in range(12):
        x = x0 + i * (bw + gap)
        fill, stroke = PALETTE["lidar"] if i else ("#bfdbfe", "#1d4ed8")
        b.append(f'<rect x="{x}" y="{ytop}" width="{bw}" height="32" rx="4" fill="{fill}" stroke="{stroke}" stroke-width="1.3"/>')
        b.append(f'<text x="{x + bw / 2}" y="{ytop + 20}" text-anchor="middle" font-size="12" fill="{D}">blk {i}</text>')
    fx = x0 + 12 * (bw + gap)
    b.append(f'<rect x="{fx}" y="{ytop}" width="{700 - fx}" height="32" rx="4" fill="{PALETTE["imu"][0]}" stroke="{PALETTE["imu"][1]}" stroke-width="1.3"/>')
    b.append(f'<text x="{fx + (700 - fx) / 2}" y="{ytop + 20}" text-anchor="middle" font-size="12" fill="{D}">footer</text>')
    b.append(label(x0 + 6 * (bw + gap) - 1, 42, "12 blocks × 103 bytes = 1236 bytes", anchor="middle", size=12.5, weight="400"))
    b.append(label(fx + (700 - fx) / 2, 42, "6 bytes", anchor="middle", size=12.5, weight="400"))
    # zoom lines: block 0 -> zoomed block (nothing else lives in this band)
    b.append(f'<path d="M 20 {ytop + 32} L 20 150" stroke="#2563eb" stroke-width="1" stroke-dasharray="3 3"/>')
    b.append(f'<path d="M 66 {ytop + 32} L 700 150" stroke="#2563eb" stroke-width="1" stroke-dasharray="3 3"/>')

    # zoomed block 0
    b.append(label(20, 144, "One block: 103 bytes   (multi-byte fields are little-endian)", size=13.5, weight="700", color=D))
    segs = [  # x, w, title, format, bytes, kind
        (20, 66, "flag", "0xFF 0xEE", "bytes 0-1", "net"),
        (86, 74, "azimuth", "u16, 0.01°", "bytes 2-3", "lidar"),
        (160, 96, "motor angle", "s24, Q14 rad", "bytes 4-6", "map"),
        (256, 444, "32 channels × 3 bytes", "channels 0-15: first firing sequence;  16-31: second", "bytes 7-102", "lidar"),
    ]
    for x, w, t, f, by, kind in segs:
        fill, stroke = PALETTE[kind]
        b.append(f'<rect x="{x}" y="156" width="{w}" height="56" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
        b.append(f'<text x="{x + w / 2}" y="174" text-anchor="middle" font-size="12.5" font-weight="600" fill="{D}">{html.escape(t)}</text>')
        b.append(f'<text x="{x + w / 2}" y="190" text-anchor="middle" font-size="11" fill="{D}">{html.escape(f)}</text>')
        b.append(f'<text x="{x + w / 2}" y="205" text-anchor="middle" font-size="11" fill="#475569">{html.escape(by)}</text>')
    b.append(label(208, 230, "added by YOUR parser", anchor="middle", size=12, weight="600", color="#b45309"))

    # channel zoom
    b.append('<path d="M 256 212 L 256 288" stroke="#2563eb" stroke-width="1" stroke-dasharray="3 3"/>')
    b.append('<path d="M 270 212 L 496 288" stroke="#2563eb" stroke-width="1" stroke-dasharray="3 3"/>')
    b.append(label(256, 278, "One channel: 3 bytes", size=13.5, weight="700", color=D))
    ch = [(256, 80, "distance low"), (336, 80, "distance high"), (416, 80, "reflectivity")]
    for i, (x, w, t) in enumerate(ch):
        fill, stroke = PALETTE["lidar"] if i < 2 else PALETTE["net"]
        b.append(f'<rect x="{x}" y="292" width="{w}" height="32" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
        b.append(f'<text x="{x + w / 2}" y="313" text-anchor="middle" font-size="12" fill="{D}">{t}</text>')
    b.append(label(256, 344, "distance = low + high × 256 counts;  × 0.002 m per count  (0 = no return)", size=12, weight="400"))
    b.append(label(256, 361, "reflectivity is not used by the mapper", size=12, weight="400"))

    # footer detail
    b.append(label(20, 278, "Footer: 6 bytes", size=13.5, weight="700", color=D))
    for i, t in enumerate(["timestamp: u32, µs since", "the top of the hour", "return mode: 1 byte", "sensor model: 1 byte"]):
        b.append(label(20, 298 + i * 17, t, size=12, weight="400"))
    return svg(720, 372, "".join(b), pct=90)


def build_diagram() -> str:
    b = []
    D = "#0f172a"
    # sources
    b.append(box(20, 50, 120, 44, ["main.c"], "lidar"))
    b.append(box(20, 120, 120, 44, ["geometry.c"], "lidar"))
    b.append(label(80, 36, "source files", anchor="middle", size=12.5, weight="700", color=D))
    # compile
    b.append(arrow([(140, 72), (230, 72)]))
    b.append(arrow([(140, 142), (230, 142)]))
    b.append(label(185, 62, "compile", anchor="middle", size=12.5))
    b.append(label(185, 182, "(each file on its own)", anchor="middle", size=11.5, weight="400"))
    # objects
    b.append(box(230, 50, 120, 44, ["main.o"], "map"))
    b.append(box(230, 120, 120, 44, ["geometry.o"], "map"))
    b.append(label(290, 36, "object files", anchor="middle", size=12.5, weight="700", color=D))
    # linker
    b.append(arrow([(350, 72), (410, 96)]))
    b.append(arrow([(350, 142), (410, 118)]))
    b.append(box(410, 76, 110, 62, ["linker", "joins them up"], "out"))
    b.append(box(410, 4, 110, 32, ["libc, libm"], "net", bold_first=False))
    b.append(arrow([(465, 36), (465, 76)]))
    b.append(label(528, 24, "library code", size=11.5, weight="400"))
    # executable
    b.append(arrow([(520, 107), (580, 107)]))
    b.append(box(580, 80, 120, 54, ["program", "runs from main()"], "imu"))
    b.append(label(640, 60, "executable", anchor="middle", size=12.5, weight="700", color=D))
    return svg(720, 200, "".join(b), pct=90)


def memory_diagram() -> str:
    b = []
    D = "#0f172a"
    b.append(label(8, 16, "Memory: each box is one byte; the number under it is its address", size=13, weight="700", color=D))
    cw, x0, y = 43, 8, 58
    labels = {0: "x", 8: "p"}
    for i in range(16):
        x = x0 + i * (cw + 1)
        if i < 4:
            kind, txt = "lidar", ["2A", "00", "00", "00"][i]
        elif i < 8:
            kind, txt = "net", ""
        else:
            kind, txt = "map", ["E8", "03", "00", "00", "00", "00", "00", "00"][i - 8]
        fill, stroke = PALETTE[kind]
        b.append(f'<rect x="{x}" y="{y}" width="{cw}" height="38" fill="{fill}" stroke="{stroke}" stroke-width="1.4"/>')
        if txt:
            b.append(f'<text x="{x + cw / 2}" y="{y + 24}" text-anchor="middle" font-size="13" fill="{D}" font-family="Consolas, monospace">{txt}</text>')
        b.append(f'<text x="{x + cw / 2}" y="{y + 54}" text-anchor="middle" font-size="10.5" fill="#475569">{1000 + i}</text>')
    # group labels
    b.append(label(x0 + 2 * (cw + 1), 50, "x: int = 42   (4 bytes)", anchor="middle", size=12, color="#1d4ed8"))
    b.append(label(x0 + 12 * (cw + 1), 50, "p: int * = 1000   (8 bytes, an address)", anchor="middle", size=12, color="#b45309"))
    # pointer arrow: from p, down and back to x
    px, xx = x0 + 12 * (cw + 1), x0 + 2 * (cw + 1)
    b.append(f'<path d="M {px} 120 C {px} 160, {xx} 160, {xx} 124" fill="none" stroke="#b45309" stroke-width="1.8" marker-end="url(#ah)"/>')
    b.append(label((px + xx) / 2, 176, "p holds the address of x, so  *p  reads and writes x", anchor="middle", size=12, weight="400"))

    # array + pointer arithmetic
    b.append(label(8, 208, "An array is boxes side by side.  p = data;  p + 2  is two elements further on.", size=13, weight="700", color=D))
    vals = ["28", "23", "FF", "EE", "10", "00"]
    aw, ax0, ay = 70, 120, 252
    for i, v in enumerate(vals):
        x = ax0 + i * (aw + 2)
        fill, stroke = PALETTE["lidar"]
        b.append(f'<rect x="{x}" y="{ay}" width="{aw}" height="32" fill="{fill}" stroke="{stroke}" stroke-width="1.4"/>')
        b.append(f'<text x="{x + aw / 2}" y="{ay + 21}" text-anchor="middle" font-size="13" fill="{D}" font-family="Consolas, monospace">{v}</text>')
        b.append(f'<text x="{x + aw / 2}" y="{ay + 48}" text-anchor="middle" font-size="11" fill="#475569" font-family="Consolas, monospace">data[{i}]</text>')
    b.append(arrow([(ax0 + aw / 2, 230), (ax0 + aw / 2, 249)], color="#b45309"))
    b.append(label(ax0 + aw / 2, 226, "p", anchor="middle", size=12.5, color="#b45309"))
    b.append(arrow([(ax0 + 2 * (aw + 2) + aw / 2, 230), (ax0 + 2 * (aw + 2) + aw / 2, 249)], color="#b45309"))
    b.append(label(ax0 + 2 * (aw + 2) + aw / 2, 226, "p + 2", anchor="middle", size=12.5, color="#b45309"))
    return svg(720, 312, "".join(b), pct=92)


def stack_heap_diagram() -> str:
    b = []
    D = "#0f172a"
    b.append(group(14, 8, 300, 236, "The stack (automatic, small)"))
    b.append(group(394, 8, 312, 236, "The heap (you ask for it, big)"))
    b.append(box(34, 40, 260, 78, ["main()", "int n  ·  DoubleList list", "list.v  (a pointer)"], "lidar"))
    b.append(box(34, 140, 260, 86, ["list_push()", "DoubleList *l  ·  double x", "(exists only during the call)"], "lidar"))
    b.append(arrow([(164, 118), (164, 140)], dashed=True))
    b.append(label(174, 133, "calls", size=11, weight="400"))
    b.append(box(414, 40, 272, 44, ["malloc / realloc: 4 doubles", "the block, until you free it"], "map"))
    b.append(box(414, 106, 272, 44, ["a later realloc: 8 doubles", "(may be at a new address)"], "map"))
    b.append(box(414, 172, 272, 54, ["free(list.v)", "give the block back, exactly once"], "out"))
    # pointer arrow from main's pointer to heap block
    b.append(arrow([(294, 90), (354, 90), (354, 62), (414, 62)]))
    b.append(label(304, 80, "points to", size=11, weight="400"))
    return svg(720, 256, "".join(b), pct=90)


def endian_diagram() -> str:
    b = []
    D = "#0f172a"
    b.append(label(8, 16, "Little-endian: the FIRST byte is the LEAST significant", size=13, weight="700", color=D))
    b.append(box(40, 30, 110, 40, ["p[0] = 0x28"], "lidar", bold_first=False))
    b.append(box(160, 30, 110, 40, ["p[1] = 0x23"], "imu", bold_first=False))
    b.append(label(95, 86, "first byte (low)", anchor="middle", size=11.5, weight="400"))
    b.append(label(215, 86, "second byte (high)", anchor="middle", size=11.5, weight="400"))
    b.append(arrow([(215, 92), (215, 112)]))
    b.append(label(228, 108, "<< 8", size=12.5))
    b.append(box(160, 114, 150, 36, ["0x2300"], "imu", bold_first=False))
    b.append(arrow([(95, 92), (95, 112)]))
    b.append(box(24, 114, 100, 36, ["0x0028"], "lidar", bold_first=False))
    b.append(arrow([(74, 152), (110, 194)]))
    b.append(arrow([(235, 152), (170, 194)]))
    b.append(label(290, 176, "OR them together  ( | )", anchor="middle", size=12.5))
    b.append(box(40, 196, 200, 40, ["0x2328  =  9000"], "map", bold_first=False))
    b.append(label(300, 222, "the bytes were 28 23 on the wire; the value is 0x2328, not 0x2823", size=12, weight="400"))
    return svg(720, 250, "".join(b), pct=80)



def device_diagram() -> str:
    b = [group(14, 8, 336, 236, "Panel thread (gpio.c, panel.c, buttons.c)")]
    b.append(group(370, 8, 336, 236, "Main thread (device.c, device_run loop)"))
    b.append(box(30, 40, 304, 36, ["gpio_read: the 3 button pins"], "net", bold_first=False))
    b.append(arrow([(182, 76), (182, 94)]))
    b.append(box(30, 94, 304, 54, ["buttons_update", "debounce, click, chord, 3-second hold"], "lidar"))
    b.append(arrow([(182, 148), (182, 166)]))
    b.append(box(30, 166, 304, 36, ["led_pattern, then gpio_write"], "net", bold_first=False))
    b.append(label(182, 228, "runs every 10 ms, never blocks", "middle", 12, "#64748b", "400"))
    b.append(box(386, 40, 304, 36, ["panel_take_events: clicks, shutdown"], "net", bold_first=False))
    b.append(arrow([(538, 76), (538, 94)]))
    b.append(box(386, 94, 304, 54, ["rxq_pop one datagram", "recorder_write + pipeline_feed"], "imu"))
    b.append(arrow([(538, 148), (538, 166)]))
    b.append(box(386, 166, 304, 36, ["autosave, disk check, status line"], "net", bold_first=False))
    b.append(label(538, 228, "may be busy for seconds (ICP, saving)", "middle", 12, "#64748b", "400"))
    b.append(arrow([(334, 112), (386, 112)]))
    b.append(label(360, 104, "clicks", "middle", 11))
    b.append(arrow([(386, 184), (334, 184)], dashed=True))
    b.append(label(360, 176, "state", "middle", 11))
    b.append(box(30, 276, 304, 52, ["3 buttons + 3 LEDs", "GPIO 2, 17, 5  and  3, 27, 6"], "out"))
    b.append(arrow([(182, 276), (182, 244)]))
    b.append(box(386, 276, 304, 52, ["scan_YYYYMMDD_HHMMSS/", "map.laz  trajectory.tum  raw.rec  session.log"], "map"))
    b.append(arrow([(538, 244), (538, 276)]))
    b.append(label(14, 366, "What the main thread is doing (the LED pattern follows this)", size=13))
    b.append(box(30, 384, 150, 46, ["IDLE", "LED 2 solid"], "net"))
    b.append(box(285, 384, 170, 46, ["RECORDING", "LED 1 blinks, then solid"], "lidar"))
    b.append(box(560, 384, 130, 46, ["SAVING", "LED 2 blinks"], "map"))
    b.append(arrow([(180, 407), (285, 407)]))
    b.append(label(232, 399, "button 1", "middle", 12))
    b.append(arrow([(455, 407), (560, 407)]))
    b.append(label(507, 399, "button 2", "middle", 12))
    b.append(arrow([(625, 430), (625, 472), (105, 472), (105, 430)]))
    b.append(label(365, 464, "file written", "middle", 12))
    b.append(label(14, 508, "Button 3 flips SLAM on/off at any time (LED 3 shows it).", size=13, weight="400"))
    b.append(label(14, 530, "Buttons 1+2+3 held 3 s: save any recording, then power the Pi off.", size=13, weight="400"))
    return svg(720, 546, "".join(b), pct=92)


def wiring_diagram() -> str:
    """Three illuminated push buttons -> the Pi's 40-pin header (page-1 figure of 14_button_led_wiring)."""
    b = []
    buttons = [
        ("Button 1: start recording", ("black", "#111827"), ("green", "#22c55e"), "pin 3 · GPIO 2", "pin 5 · GPIO 3"),
        ("Button 2: stop recording", ("white", "#ffffff"), ("blue", "#3b82f6"), "pin 11 · GPIO 17", "pin 13 · GPIO 27"),
        ("Button 3: SLAM on / off", ("yellow", "#facc15"), ("red", "#ef4444"), "pin 29 · GPIO 5", "pin 31 · GPIO 6"),
    ]
    b.append(label(14, 18, "Illuminated push button (switch + LED inside)", size=13))
    b.append(label(500, 18, "Raspberry Pi 40-pin header", size=13))
    for i, (title, sw, led, sw_pin, led_pin) in enumerate(buttons):
        y0 = 30 + i * 128
        b.append(group(14, y0, 300, 112, title))
        for row, (kind, text, col, pin) in enumerate((("lidar", "switch contact", sw, sw_pin),
                                                     ("map", "built-in LED", led, led_pin))):
            ry = y0 + 34 + row * 38
            fill, stroke = PALETTE[kind]
            b.append(f'<rect x="30" y="{ry}" width="268" height="30" rx="6" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
            b.append(f'<circle cx="48" cy="{ry + 15}" r="7" fill="{col[1]}" stroke="#475569" stroke-width="1.2"/>')
            b.append(label(64, ry + 20, f"{text}  ·  {col[0]} wire", size=13, weight="400", color="#0f172a"))
            b.append(arrow([(298, ry + 15), (500, ry + 15)]))
            b.append(box(500, ry, 206, 30, [pin], "out", size=13))
    b.append(group(14, 418, 692, 78, "Every button and LED has a second terminal"))
    b.append(label(30, 462, "The other terminal of each switch and each LED goes to ground (any GND pin: 6, 9, 14, 20, 25, 30, 34, 39).",
                   size=12.5, weight="400", color="#0f172a"))
    b.append(label(30, 482, "Switch: pin is pulled up, pressing connects it to ground (reads low).   LED: pin driven high lights it.",
                   size=12.5, weight="400", color="#0f172a"))
    return svg(720, 506, "".join(b), pct=96)


def click_diagram() -> str:
    b = []  # drawn inside translate(46, 0) so the row labels have room on the left
    def row(y, name, bars, color="#2563eb"):
        out = [label(34, y + 14, name, "end", 12, "#334155", "600"),
               f'<line x1="44" y1="{y + 22}" x2="700" y2="{y + 22}" stroke="#e2e8f0" stroke-width="1"/>']
        for x0, x1 in bars:
            out.append(f'<rect x="{x0}" y="{y + 2}" width="{x1 - x0}" height="18" rx="3" fill="{color}"/>')
        return "".join(out)
    def mark(x, y0, y1, text, color):
        return (f'<line x1="{x}" y1="{y0}" x2="{x}" y2="{y1}" stroke="{color}" stroke-width="1.6" stroke-dasharray="4 3"/>'
                + label(x + 5, y0 + 12, text, "start", 12, color))
    b.append(label(14, 22, "A. One click: the action happens when you let go", size=14))
    b.append(row(36, "button 2", [(150, 260)]))
    b.append(row(62, "button 1", []))
    b.append(row(88, "button 3", []))
    b.append(mark(260, 32, 110, "click event for button 2", "#16a34a"))
    b.append(label(14, 150, "B. A chord: a second finger lands while the first is down, so nobody gets a click", size=14))
    b.append(row(164, "button 1", [(100, 330)]))
    b.append(row(190, "button 2", [(180, 400)]))
    b.append(row(216, "button 3", []))
    b.append(mark(400, 160, 238, "all released: no events", "#dc2626"))
    b.append(label(14, 278, "C. All three held for the full 3 seconds: shut down", size=14))
    b.append(row(292, "button 1", [(80, 640)]))
    b.append(row(318, "button 2", [(110, 640)]))
    b.append(row(344, "button 3", [(140, 640)]))
    b.append(f'<line x1="140" y1="372" x2="640" y2="372" stroke="#475569" stroke-width="1.6" marker-end="url(#ah)"/>')
    b.append(label(390, 390, "all three down for hold_s = 3 s", "middle", 12))
    b.append(mark(640, 288, 362, "shutdown fires", "#dc2626"))
    b.append(label(14, 424, "Each reading must stay the same for 30 ms before it counts (that removes switch bounce).", size=12, weight="400", color="#64748b"))
    return svg(780, 438, '<g transform="translate(46,0)">' + "".join(b) + "</g>", pct=92)


def laz_layout_diagram() -> str:
    b = [label(14, 22, "The whole file", size=14)]
    parts = [("LAS header", "227 B", 70, "lidar"), ("VLR", "94 B", 52, "imu"), ("ptr", "8 B", 36, "out"),
             ("chunk 1", "50 000 pts", 150, "map"), ("chunk 2", "50 000 pts", 150, "map"),
             ("...", "", 40, "net"), ("chunk table", "sizes", 92, "out")]
    x = 14
    xs = {}
    for name, sub, w, kind in parts:
        b.append(box(x, 34, w, 54, [name, sub] if sub else [name], kind, size=12))
        xs[name] = (x, w)
        x += w + 4
    px = xs["ptr"][0] + xs["ptr"][1] / 2
    tx = xs["chunk table"][0] + xs["chunk table"][1] / 2
    b.append(f'<path d="M {px} 88 L {px} 118 L {tx} 118 L {tx} 90" fill="none" stroke="#7c3aed" stroke-width="1.6" '
             f'stroke-dasharray="5 4" marker-end="url(#ah)"/>')
    b.append(label((px + tx) / 2, 134, "ptr = file offset of the chunk table (filled in when the file is closed)", "middle", 12, "#7c3aed"))
    b.append(label(14, 172, "Inside one chunk (the models start from scratch in every chunk)", size=14))
    b.append(box(14, 184, 150, 54, ["point 1", "stored raw, 20 bytes"], "lidar", size=12))
    b.append(box(168, 184, 524, 54, ["points 2 to 50 000", "arithmetic-coded: about 5 bytes per point for the simulated room's map"], "imu", size=12))
    b.append(label(14, 274, "Inside the VLR (a labelled block that tells a reader how to decode)", size=14))
    b.append(box(14, 286, 180, 50, ["user id", '"laszip encoded"'], "net", size=12))
    b.append(box(198, 286, 120, 50, ["record id", "22204"], "net", size=12))
    b.append(box(322, 286, 370, 50, ["payload (40 B)", "chunked, arithmetic coder, POINT10 v2, chunk 50000"], "net", size=12))
    b.append(label(14, 372, "Why chunks? A reader can decode any chunk without the others, and a writer holds only one in memory.", size=12, weight="400", color="#64748b"))
    return svg(720, 388, "".join(b), pct=92)


def laz_predict_diagram() -> str:
    b = [label(14, 22, "How one coordinate becomes a few bits (numbers are an illustration)", size=14)]
    b.append(box(14, 40, 120, 64, ["new x", "1012"], "lidar"))
    b.append(box(174, 40, 120, 64, ["step", "1012 - 1000 = 12"], "net", size=12))
    b.append(box(334, 40, 150, 64, ["prediction", "median of the last", "5 steps = 10"], "imu", size=12))
    b.append(box(524, 40, 170, 64, ["corrector", "12 - 10 = 2"], "map"))
    b.append(arrow([(134, 72), (174, 72)]))
    b.append(arrow([(294, 72), (334, 72)]))
    b.append(arrow([(484, 72), (524, 72)]))
    b.append(box(14, 150, 200, 64, ["how many bits?", "k = 1  (2 fits in 1 bit)"], "net", size=12))
    b.append(box(254, 150, 200, 64, ["adaptive model", "if k = 1 is common it", "costs a fraction of a bit"], "imu", size=12))
    b.append(box(494, 150, 200, 64, ["arithmetic coder", "narrows an interval;", "its bytes are the file"], "out", size=12))
    b.append(arrow([(609, 104), (609, 126), (114, 126), (114, 150)]))
    b.append(arrow([(214, 182), (254, 182)]))
    b.append(arrow([(454, 182), (494, 182)]))
    b.append(label(14, 252, "The reader runs the same predictor and models, adds the corrector back, and gets 1012 exactly.", size=12, weight="400", color="#64748b"))
    b.append(label(14, 272, "Smooth scans give small correctors, and small correctors are cheap: that is the whole trick.", size=12, weight="400", color="#64748b"))
    return svg(720, 286, "".join(b), pct=92)


FIGURES = [
    (("Raspberry Pi", "mobile_scan"), flow_diagram, "Data flow from the sensors to the saved map (everything runs on the Pi)"),
    (("12 blocks of 103 bytes",), packet_diagram, "Layout of one modified LiDAR packet"),
    (("figure: build pipeline",), build_diagram, "From source files to a running program"),
    (("figure: memory and pointers",), memory_diagram, "Memory is numbered bytes; a pointer is a variable holding an address"),
    (("figure: stack and heap",), stack_heap_diagram, "The two places a program keeps data"),
    (("figure: device mode",), device_diagram, "The stand-alone scanner: a panel thread that never blocks, and a main thread that does the work"),
    (("figure: button wiring",), wiring_diagram, "How the three illuminated buttons connect to the Pi header (wire colours are the schematic net names)"),
    (("figure: click versus chord",), click_diagram, "Why clicks fire on release, and how the shutdown gesture is told apart"),
    (("figure: laz layout",), laz_layout_diagram, "Layout of a LAZ file"),
    (("figure: predict and code",), laz_predict_diagram, "From a coordinate to compressed bits"),
    (("figure: little-endian",), endian_diagram, "Assembling a 16-bit little-endian number from two bytes"),
]

CSS = """
@page { size: Letter; margin: 0.65in 0.75in 0.7in 0.75in; }
* { box-sizing: border-box; }
body { font-family: 'Segoe UI', Calibri, Arial, sans-serif; font-size: 10.5pt; line-height: 1.5;
       color: #1e293b; margin: 0; }
h1 { font-size: 23pt; line-height: 1.2; color: #0f172a; margin: 0 0 6pt; padding-bottom: 6pt;
     border-bottom: 3px solid #2563eb; break-after: avoid; }
h1:not(:first-of-type) { margin-top: 26pt; }
h2 { font-size: 15pt; color: #1d4ed8; margin: 20pt 0 6pt; break-after: avoid; }
h3 { font-size: 12pt; color: #0f172a; margin: 15pt 0 4pt; break-after: avoid; }
p { margin: 0 0 8pt; orphans: 3; widows: 3; }
ul, ol { margin: 0 0 9pt; padding-left: 20pt; }
li { margin-bottom: 3pt; }
hr { border: 0; border-top: 1px solid #cbd5e1; margin: 14pt 0; }
code { font-family: Consolas, 'Cascadia Mono', 'Courier New', monospace; font-size: 9.2pt;
       background: #eef2f7; padding: 0.5pt 3pt; border-radius: 3px; color: #0f172a; }
pre { background: #f6f8fa; border: 1px solid #d8dee4; border-left: 3px solid #2563eb; border-radius: 4px;
      padding: 8pt 10pt; margin: 0 0 10pt; white-space: pre-wrap; word-break: break-word;
      break-inside: avoid; font-size: 8.2pt; line-height: 1.45; }
h1 code, h2 code, h3 code { font-size: 0.8em; background: #e2e8f0; padding: 1pt 5pt; }
hr:has(+ h1) { display: none; }
pre code { background: none; padding: 0; font-size: inherit; }
blockquote { margin: 0 0 9pt; padding: 6pt 12pt; background: #fffbeb; border-left: 3px solid #d97706;
             border-radius: 3px; break-inside: avoid; }
blockquote p { margin: 0 0 6pt; }
blockquote p:last-child { margin-bottom: 0; }
blockquote.lesson { background: #f0fdf4; border-left: 4px solid #16a34a; break-inside: auto;
                    padding: 7pt 12pt 8pt; margin: 4pt 0 12pt; }
blockquote.lesson > p:first-child { color: #166534; }
blockquote.lesson > p:first-child strong { color: #166534; }
blockquote.lesson pre { break-inside: auto; background: #ffffff; border-color: #bbf7d0; border-left-color: #16a34a; margin: 6pt 0; }
blockquote.lesson table { margin: 4pt 0 8pt; background: #ffffff; }
blockquote.lesson ul, blockquote.lesson ol { margin-bottom: 5pt; }
table { border-collapse: collapse; width: 100%; margin: 0 0 11pt; font-size: 9.6pt; table-layout: auto; }
tr { break-inside: avoid; }
td, th { overflow-wrap: anywhere; }
td code { overflow-wrap: anywhere; }
td:first-child code { white-space: nowrap; overflow-wrap: normal; }
p:has(+ figure) { break-after: avoid; }
th { white-space: nowrap; overflow-wrap: normal; background: #e2e8f0; text-align: left; padding: 5pt 7pt; border: 1px solid #cbd5e1; }
td { padding: 4.5pt 7pt; border: 1px solid #cbd5e1; vertical-align: top; }
tr:nth-child(even) td { background: #f8fafc; }
figure { margin: 6pt 0 12pt; break-inside: avoid; text-align: center; }
figcaption { font-size: 9pt; color: #64748b; margin-top: 3pt; }
strong { color: #0f172a; }
"""


EXTS = ["tables", "fenced_code", "sane_lists"]


def render(md_path: str) -> str:
    text = open(md_path, encoding="utf-8").read()

    # Blockquotes are rendered on their own (python-markdown does not parse fenced code inside them).
    lines, out, quotes, in_fence, i = text.split("\n"), [], [], False, 0
    while i < len(lines):
        line = lines[i]
        if line.startswith("```"):
            in_fence = not in_fence
        if line.startswith(">") and not in_fence:
            run = []
            while i < len(lines) and lines[i].startswith(">"):
                run.append(re.sub(r"^> ?", "", lines[i]))
                i += 1
            quotes.append("\n".join(run))
            out.append(f"\n\nQUOTEBLOCK{len(quotes) - 1}END\n\n")
            continue
        out.append(line)
        i += 1
    body = markdown.markdown("\n".join(out), extensions=EXTS)

    def put_quote(match):
        q = quotes[int(match.group(1))]
        cls = ' class="lesson"' if q.lstrip().startswith("**C lesson") else ""
        return f"<blockquote{cls}>{markdown.markdown(q, extensions=EXTS)}</blockquote>"

    body = re.sub(r"<p>QUOTEBLOCK(\d+)END</p>", put_quote, body)

    def swap(match):
        block = match.group(0)
        plain = html.unescape(re.sub(r"<[^>]+>", "", block))
        for markers, builder, caption in FIGURES:
            if all(m in plain for m in markers):
                return f"<figure>{builder()}<figcaption>{caption}</figcaption></figure>"
        return block

    body = re.sub(r"<pre><code>.*?</code></pre>", swap, body, flags=re.S)
    # Long code excerpts may split across pages (otherwise they leave a half-empty page behind).
    body = re.sub(r"<pre><code([^>]*)>(.*?)</code></pre>",
                  lambda m: ('<pre style="break-inside:auto"><code' + m.group(1) + ">" + m.group(2) + "</code></pre>")
                  if m.group(2).count(chr(10)) > 22 else m.group(0), body, flags=re.S)
    title = os.path.basename(md_path)
    return (f"<!doctype html><html><head><meta charset='utf-8'><title>{html.escape(title)}</title>"
            f"<style>{CSS}</style></head><body>{body}</body></html>")


def find_browser() -> str:
    for p in BROWSERS:
        if os.path.exists(p):
            return p
    sys.exit("Could not find Edge or Chrome; edit BROWSERS in this script.")


def main() -> int:
    os.makedirs(OUT, exist_ok=True)
    browser = find_browser()
    names = sorted(f for f in os.listdir(HERE) if re.match(r"\d\d_.*\.md$", f))
    if len(sys.argv) > 1:  # e.g. `python docs/build_pdfs.py 14` builds only the files starting with 14
        names = [n for n in names if n.startswith(tuple(sys.argv[1:]))]
    for name in names:
        stem = os.path.splitext(name)[0]
        html_path = os.path.join(OUT, stem + ".html")
        pdf_path = os.path.join(OUT, stem + ".pdf")
        with open(html_path, "w", encoding="utf-8") as f:
            f.write(render(os.path.join(HERE, name)))
        subprocess.run(
            [browser, "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
             f"--print-to-pdf={pdf_path}", "file:///" + html_path.replace("\\", "/")],
            check=True, capture_output=True, timeout=120,
        )
        os.remove(html_path)
        print(f"wrote {pdf_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
