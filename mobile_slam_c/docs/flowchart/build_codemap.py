#!/usr/bin/env python3
"""
Build docs/pdf/10_code_map.pdf : a visual reference of the C code itself - which file does what,
which function calls which, and how data moves through memory.

    python docs/flowchart/build_codemap.py

Every function name, file name and line number in the drawings is looked up in src/*.c when this
script runs, and every code excerpt is copied verbatim from the source, so the PDF cannot drift
out of sync silently (the script stops with an error if something it expects is missing).
"""
import html
import io
import os
import re
import struct
import subprocess
import sys
import base64

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.dirname(HERE)
ROOT = os.path.dirname(DOCS)
SRC = os.path.join(ROOT, "src")
OUT = os.path.join(DOCS, "pdf")
sys.path.insert(0, DOCS)
from build_pdfs import PALETTE, FONT, find_browser  # noqa: E402

MONO = "Consolas, 'Courier New', monospace"

# ── source lookups ────────────────────────────────────────────────────────────
FILES = {f: open(os.path.join(SRC, f), encoding="utf-8").read().split("\n")
         for f in sorted(os.listdir(SRC)) if f.endswith((".c", ".h"))}


def ln(f, pat, nth=0):
    """1-based line number of the nth line in src/f matching regex pat (error if missing)."""
    hits = [i + 1 for i, t in enumerate(FILES[f]) if re.search(pat, t)]
    if len(hits) <= nth:
        sys.exit(f"codemap: pattern {pat!r} not found in {f}")
    return hits[nth]


def block(f, start, end, skip=()):
    """(first_line_no, lines) from the line matching `start` to the next line matching `end` inclusive,
    dedented. Lines matching any regex in `skip` are removed."""
    a = ln(f, start)
    b = next((i + 1 for i in range(a - 1, len(FILES[f])) if re.search(end, FILES[f][i])), None)
    if b is None:
        sys.exit(f"codemap: end {end!r} not found in {f}")
    lines = FILES[f][a - 1:b]
    lines = [t for t in lines if not any(re.search(s, t) for s in skip)]
    ind = min((len(t) - len(t.lstrip()) for t in lines if t.strip()), default=0)
    return a, [t[ind:].rstrip() for t in lines]


def nlines(f):
    return len(FILES[f])


def esc(t):
    return html.escape(str(t), quote=False)


# ── SVG drawing helpers ───────────────────────────────────────────────────────
def svg(w, h, body, width=None, maxh=9.0):
    if width is None:   # shrink tall drawings so they fit on one page (page text width ~7.6 in)
        width = f"{min(100.0, 100.0 * maxh * w / (7.6 * h)):.1f}%"
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" style="display:block;margin:0 auto;width:{width}" font-family="{FONT}">'
            f'<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
            f'<path d="M 0 0 L 10 5 L 0 10 z" fill="#475569"/></marker>'
            f'<marker id="ahl" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">'
            f'<path d="M 0 0 L 10 5 L 0 10 z" fill="#94a3b8"/></marker></defs>{body}</svg>')


def nb(x, y, w, h, title, subs=(), kind="net", ref=None, num=None, tsize=13, ssize=10.5, mono_title=False):
    """A labelled box (x,y = top-left). Title bold, optional sub lines, optional 'file.c:123' ref."""
    fill, stroke = PALETTE[kind]
    o = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="7" fill="{fill}" stroke="{stroke}" stroke-width="1.6"/>']
    fam = f' font-family="{MONO}"' if mono_title else ""
    o.append(f'<text x="{x + 10}" y="{y + 8 + tsize}" font-size="{tsize}" font-weight="700" fill="#0f172a"{fam}>{esc(title)}</text>')
    for i, s in enumerate(subs):
        o.append(f'<text x="{x + 10}" y="{y + 10 + tsize + (i + 1) * (ssize + 3.5)}" font-size="{ssize}" fill="#334155">{esc(s)}</text>')
    if ref:
        o.append(f'<text x="{x + w - 7}" y="{y + h - 6}" text-anchor="end" font-size="9" fill="{stroke}" font-family="{MONO}">{esc(ref)}</text>')
    if num is not None:
        o.append(f'<circle cx="{x}" cy="{y}" r="11" fill="{stroke}"/><text x="{x}" y="{y + 4.5}" text-anchor="middle" font-size="12" font-weight="700" fill="#fff">{num}</text>')
    return "".join(o)


def arrow(pts, dashed=False, color="#475569", lab=None, lx=0, ly=0, anchor="start", width=1.9):
    d = "M " + " L ".join(f"{a} {b}" for a, b in pts)
    dash = ' stroke-dasharray="5 4"' if dashed else ""
    o = f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}"{dash} marker-end="url(#ah)"/>'
    if lab:
        o += f'<text x="{lx}" y="{ly}" text-anchor="{anchor}" font-size="10.5" font-weight="600" fill="{color}">{esc(lab)}</text>'
    return o


def text(x, y, t, size=11, color="#334155", weight="400", anchor="start", mono=False):
    fam = f' font-family="{MONO}"' if mono else ""
    return f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" font-weight="{weight}" text-anchor="{anchor}"{fam}>{esc(t)}</text>'


def diamond(cx, cy, w, h, l1, l2=""):
    o = (f'<polygon points="{cx},{cy - h} {cx + w},{cy} {cx},{cy + h} {cx - w},{cy}" fill="#fff7ed" stroke="#d97706" stroke-width="1.7"/>'
         f'<text x="{cx}" y="{cy - 1}" text-anchor="middle" font-size="11.5" font-weight="700" fill="#0f172a">{esc(l1)}</text>')
    if l2:
        o += f'<text x="{cx}" y="{cy + 12}" text-anchor="middle" font-size="9.5" fill="#334155">{esc(l2)}</text>'
    return o


def code_panel(x, y, w, first_line, lines, fname, size=8.6, marks=None, title=None):
    """Verbatim source lines with line numbers. marks: {substring: number} draws a numbered dot at the left."""
    lh = size + 3.6
    h = len(lines) * lh + 34
    o = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="#0f172a"/>']
    o.append(f'<text x="{x + 10}" y="{y + 15}" font-size="9.5" fill="#94a3b8" font-family="{MONO}">{esc(title or fname)}</text>')
    for i, t in enumerate(lines):
        yy = y + 26 + (i + 1) * lh - 3
        o.append(f'<text x="{x + 30}" y="{yy}" font-size="{size - 0.6}" fill="#64748b" text-anchor="end" font-family="{MONO}">{first_line + i}</text>')
        o.append(f'<text xml:space="preserve" x="{x + 36}" y="{yy}" font-size="{size}" fill="#e2e8f0" font-family="{MONO}">{esc(t)}</text>')
        if marks:
            for sub, n in marks.items():
                if sub in t:
                    o.append(f'<circle cx="{x + w - 14}" cy="{yy - 3}" r="8" fill="#f59e0b"/>'
                             f'<text x="{x + w - 14}" y="{yy + 0.5}" text-anchor="middle" font-size="10" font-weight="700" fill="#0f172a">{n}</text>')
    return "".join(o), h


def fig(f, width="100%"):
    buf = io.BytesIO()
    f.savefig(buf, format="png", bbox_inches="tight", facecolor="white", dpi=170)
    plt.close(f)
    return f'<img style="width:{width}" src="data:image/png;base64,{base64.b64encode(buf.getvalue()).decode()}">'


# ══ PAGE 1: layers and who-includes-who ═══════════════════════════════════════
def page_layers():
    b = []
    cols = {"lidar": "lidar", "imu": "imu", "map": "map", "out": "out", "net": "net"}
    pos = {  # name: (cx, top, kind, role lines)
        "mobile_scan": (360, 18, "net", ["main(), options, live + replay loops"]),
        "output": (120, 128, "out", ["save map + trajectory"]),
        "pipeline": (360, 128, "net", ["glue: datagram in, pose out"]),
        "rxqueue": (610, 128, "net", ["thread-safe ring buffer"]),
        "packets": (64, 258, "lidar", ["bytes -> points / IMU"]),
        "timesync": (200, 258, "lidar", ["device clock -> PC clock"]),
        "imu": (340, 258, "imu", ["orientation filter"]),
        "mapper": (478, 258, "map", ["scan assembly + SLAM step"]),
        "recording": (652, 258, "net", ["record / replay file"]),
        "icp": (400, 388, "map", ["scan-to-map matching"]),
        "pointcloud": (580, 388, "map", ["point list + voxel hash"]),
        "kdtree": (400, 508, "map", ["nearest-neighbour search"]),
    }
    W, H = 128, 78
    # edges (includer -> included), found from the #include lines of each module's .c/.h files
    edges = []
    for mod in pos:
        inc = set()
        for ext in (".c", ".h"):
            fn = mod + ext
            if fn in FILES:
                for t in FILES[fn]:
                    m = re.match(r'#include "(\w+)\.h"', t)
                    if m and m.group(1) in pos and m.group(1) != mod:
                        inc.add(m.group(1))
        edges += [(mod, x) for x in sorted(inc)]
    # drop edges that are implied through an intermediate module drawn in the figure (keeps it readable)
    drop = {("output", "pipeline"), ("mobile_scan", "recording"), ("pipeline", "imu"), ("output", "mapper")}
    drawn = [e for e in edges if e not in drop]
    for a, c in drawn:
        ax, ay, _, _ = pos[a]
        cx_, cy_, _, _ = pos[c]
        x1, y1 = ax, pos[a][1] + H
        x2, y2 = cx_, pos[c][1]
        if y2 <= pos[a][1] + 1:
            continue
        b.append(f'<path d="M {x1} {y1} L {x2} {y2}" stroke="#94a3b8" stroke-width="1.5" fill="none" marker-end="url(#ahl)"/>')
    for name, (cx, top, kind, role) in pos.items():
        n = nlines(name + ".c") + (nlines(name + ".h") if name + ".h" in FILES else 0)
        b.append(nb(cx - W / 2, top, W, H, name, role, kind, ref=f"{n} lines", tsize=13, ssize=9.5))
    # foundation bar
    fy = 640
    b.append(f'<rect x="20" y="{fy}" width="680" height="86" rx="10" fill="#f8fafc" stroke="#94a3b8" stroke-dasharray="6 4"/>')
    b.append(text(34, fy + 20, "Foundation: used by almost every file above", 12, "#334155", "700"))
    b.append(nb(40, fy + 30, 300, 48, "slam_math", ["Vec3 / Mat3 / Quat / Pose, lin_solve, eigen, xmalloc"], "net", ref=f"{nlines('slam_math.c') + nlines('slam_math.h')} lines", ssize=9.5))
    b.append(nb(370, fy + 30, 310, 48, "platform", ["threads, mutex, UDP sockets, clock: Linux + Windows"], "net", ref=f"{nlines('platform.c') + nlines('platform.h')} lines", ssize=9.5))
    # legend
    ly = 748
    b.append(text(20, ly, "Arrows point from a module to the module whose header it #includes (so: 'uses').", 10.5, "#475569"))
    items = [("lidar", "LiDAR data"), ("imu", "IMU data"), ("map", "mapping / matching"), ("out", "files out"), ("net", "plumbing")]
    for i, (k, t) in enumerate(items):
        fx = 20 + i * 135
        b.append(f'<rect x="{fx}" y="{ly + 12}" width="16" height="12" rx="3" fill="{PALETTE[k][0]}" stroke="{PALETTE[k][1]}"/>' + text(fx + 22, ly + 22, t, 10.5))
    # layer labels
    return svg(720, 800, "".join(b))


# ══ PAGE 2: main() ════════════════════════════════════════════════════════════
def page_main():
    first, lines = block("mobile_scan.c", r"^int main\(", r"^}", skip=(r"^\s*$",))
    # numbered markers for the steps we draw on the right
    marks = {"parse_args(argc": 1, "plat_net_init()": 2, "pipeline_create(": 3, "recorder_open(": 4,
             "run_replay(&o": 5, "run_live(&o": 5, "recorder_close(rec)": 6, "save_all(pipe": 7, "pipeline_destroy": 8}
    code, ch = code_panel(0, 0, 490, first, lines, "src/mobile_scan.c", size=7.9, marks=marks, title="src/mobile_scan.c  -  main() verbatim")
    b = [code]
    X, W = 512, 204
    steps = [
        ("parse_args", ["read the command-line options"], "net", "mobile_scan.c", r"^static void parse_args"),
        ("plat_net_init", ["Windows: WSAStartup. Linux: nothing"], "net", "platform.c", r"^int plat_net_init"),
        ("pipeline_create", ["xcalloc a Pipeline; init IMU filter,", "2 clock syncs, assembler, mapper"], "net", "pipeline.c", r"^Pipeline \*pipeline_create"),
        ("recorder_open", ["only when --record (live mode)"], "out", "recording.c", r"^Recorder \*recorder_open"),
    ]
    y = 12
    cyc = []
    for i, (nme, subs, kind, f, pat) in enumerate(steps):
        h = 22 + 14 * len(subs) + 14
        b.append(nb(X, y, W, h, nme + "()", subs, kind, ref=f"{f}:{ln(f, pat)}", num=i + 1, mono_title=True, tsize=12, ssize=9.5))
        if i:
            b.append(arrow([(X + W / 2, y - 12), (X + W / 2, y)]))
        y += h + 12
    # decision
    dy = y + 30
    b.append(arrow([(X + W / 2, y - 12), (X + W / 2, dy - 30)]))
    b.append(diamond(X + W / 2, dy, 70, 30, "o.replay ?", "(a file name given)"))
    ry = dy + 60
    b.append(arrow([(X + W / 2 - 70, dy), (X + 48, dy), (X + 48, ry)], lab="yes", lx=X + 48 - 4, ly=dy - 6, anchor="end"))
    b.append(arrow([(X + W / 2 + 70, dy), (X + W - 48, dy), (X + W - 48, ry)], lab="no", lx=X + W - 44, ly=dy - 6))
    b.append(nb(X, ry, 96, 82, "run_replay()", ["read a file;", "feed every", "datagram"], "lidar", ref=f"L{ln('mobile_scan.c', r'^static int run_replay')}", num=5, mono_title=True, tsize=11, ssize=9.5))
    b.append(nb(X + W - 96, ry, 96, 82, "run_live()", ["2 threads +", "queue (p. 3)"], "imu", ref=f"L{ln('mobile_scan.c', r'^static void run_live')}", num=5, mono_title=True, tsize=11, ssize=9.5))
    sy = ry + 82 + 34
    b.append(arrow([(X + 48, ry + 82), (X + 48, sy - 12), (X + W / 2, sy - 12), (X + W / 2, sy)]))
    b.append(arrow([(X + W - 48, ry + 82), (X + W - 48, sy - 12), (X + W / 2, sy - 12)]))
    tail = [
        ("recorder_close", ["finish the raw recording"], "out", "recording.c", r"^void recorder_close", 6),
        ("save_all", ["map.las, map.ply, trajectory.tum"], "out", "output.c", r"^void save_all", 7),
        ("pipeline_destroy", ["free every buffer"], "net", "pipeline.c", r"^void pipeline_destroy", 8),
    ]
    for i, (nme, subs, kind, f, pat, num) in enumerate(tail):
        h = 22 + 14 * len(subs) + 14
        if i:
            b.append(arrow([(X + W / 2, sy - 12), (X + W / 2, sy)]))
        b.append(nb(X, sy, W, h, nme + "()", subs, kind, ref=f"{f}:{ln(f, pat)}", num=num, mono_title=True, tsize=12, ssize=9.5))
        sy += h + 12
    # replay loop code below the code panel
    rfirst, rl = block("mobile_scan.c", r"^static int run_replay", r"^}", skip=(r"^\s*$", r"fprintf\(stderr", r"^\s*return -1;", r"^\s*\}\s*$"))
    rfirst, rl = block("mobile_scan.c", r"while \(recreader_next", r"^\s*recreader_close")
    rcode, rh = code_panel(0, ch + 22, 490, rfirst, rl, "src/mobile_scan.c", size=8.4, title="run_replay(): the heart of replay mode, verbatim")
    b.append(rcode)
    yy = ch + 22 + rh + 14
    b.append(text(4, yy, "Replay is the simplest way to run the whole system: the same bytes and", 10, "#475569"))
    b.append(text(4, yy + 14, "arrival times a live run would see, read back from a file. Everything", 10, "#475569"))
    b.append(text(4, yy + 28, "interesting happens inside pipeline_feed() (page 4).", 10, "#475569"))
    height = max(sy, yy + 24)
    return svg(720, height + 6, "".join(b))


# ══ PAGE 3: live mode, threads and the queue ══════════════════════════════════
def page_live():
    import math
    b = []
    Lx, Lw, Mx, Mw = 4, 226, 490, 226
    b.append(text(Lx, 16, "THREADS 1 and 2  (two copies of listener_main)", 11.5, "#166534", "700"))
    b.append(text(Mx, 16, "MAIN THREAD  (run_live)", 11.5, "#1e3a8a", "700"))
    b.append(text(360, 16, "RxQueue  (ring buffer)", 11.5, "#0f172a", "700", "middle"))
    steps = [
        ("plat_udp_recv()", ["sleeps until a datagram arrives", "(or 200 ms passes)"], "lidar", "platform.c", r"^int plat_udp_recv"),
        ("plat_now_s()", ["stamp the arrival time HERE;", "nothing else delays this thread"], "lidar", "platform.c", r"^double plat_now_s"),
        ("rxq_push()", ["copy bytes into the next free slot;", "full? drop it, never block"], "lidar", "rxqueue.c", r"^int rxq_push"),
    ]
    y = 30
    mids = []
    for i, (n, sub, k, f, pat) in enumerate(steps):
        b.append(nb(Lx, y, Lw, 62, n, sub, k, ref=f"{f}:{ln(f, pat)}", mono_title=True, tsize=12, ssize=9.2, num=i + 1))
        if i:
            b.append(arrow([(Lx + Lw / 2, y - 14), (Lx + Lw / 2, y)]))
        mids.append(y + 31)
        y += 76
    b.append(text(Lx + 4, y + 2, "repeat until the atomic 'stop' flag is set", 9.5, "#166534", "600"))
    b.append(nb(Lx, y + 14, Lw, 62, "same code, other port", ["LiDAR: UDP 9000 (4 MB socket buffer)", "IMU: UDP 5005 (1 MB socket buffer)"], "imu", tsize=11, ssize=9.2))
    # ring
    cx, cy, r = 360, 168, 60
    n_slots, filled = 12, [2, 3, 4, 5, 6]
    for i in range(n_slots):
        a0 = 2 * math.pi * i / n_slots - math.pi / 2
        a1 = 2 * math.pi * (i + 1) / n_slots - math.pi / 2
        ro, ri = r + 24, r - 6
        pts = [(cx + ro * math.cos(a0), cy + ro * math.sin(a0)), (cx + ro * math.cos(a1), cy + ro * math.sin(a1)),
               (cx + ri * math.cos(a1), cy + ri * math.sin(a1)), (cx + ri * math.cos(a0), cy + ri * math.sin(a0))]
        fill = "#bfdbfe" if i in filled else "#f1f5f9"
        stroke = "#2563eb" if i in filled else "#94a3b8"
        b.append(f'<polygon points="{" ".join(f"{x:.1f},{y_:.1f}" for x, y_ in pts)}" fill="{fill}" stroke="{stroke}" stroke-width="1.3"/>')
    b.append(text(cx, cy - 2, "8192", 13, "#0f172a", "700", "middle"))
    b.append(text(cx, cy + 12, "slots", 10, "#475569", "400", "middle"))
    b.append(text(cx + 30, cy - 92, "head = oldest item", 9.5, "#dc2626", "700"))
    b.append(text(cx, 276, "Each slot (RxItem, 2072 bytes) holds:", 10, "#334155", "700", "middle"))
    b.append(text(cx, 290, "stream | rx_s | len | data[2048]", 9.5, "#334155", "400", "middle", True))
    b.append(text(cx, 306, "blue = in use, grey = free;  8192 x 2072 B = ~17 MB heap", 9.8, "#475569", "400", "middle"))
    b.append(text(cx, 320, "head and count wrap round with  % cap", 9.8, "#475569", "400", "middle"))
    b.append(nb(250, 332, 220, 58, "mutex + condition variable", ["one lock guards head/count;", "the condvar wakes a sleeping pop"], "net", tsize=10.5, ssize=9.2, ref=f"rxqueue.c:{ln('rxqueue.c', r'plat_cond_signal')}"))
    b.append(arrow([(Lx + Lw, mids[2]), (cx - 83, cy + 28)], color="#16a34a", lab="push", lx=Lx + Lw + 4, ly=mids[2] - 14))
    # main lane
    msteps = [
        ("rxq_pop(&queue, &item, 200)", ["wait up to 200 ms for a slot,", "copy it out"], "map", "rxqueue.c", r"^int rxq_pop"),
        ("recorder_write()", ["(only with --record) save the raw", "bytes + arrival time to a file"], "out", "recording.c", r"^void recorder_write"),
        ("pipeline_feed()", ["the whole SLAM pipeline for", "this one datagram (page 4)"], "map", "pipeline.c", r"^void pipeline_feed"),
        ("every 1 s: status line", ["pipeline_status_line(), puts()"], "net", "pipeline.c", r"^void pipeline_status_line"),
        ("every --save-every s", ["save_all(): autosave the map"], "out", "output.c", r"^void save_all"),
    ]
    y2 = 30
    first_mid = None
    for i, (n, sub, k, f, pat) in enumerate(msteps):
        hh = 62 if len(sub) > 1 else 48
        b.append(nb(Mx, y2, Mw, hh, n, sub, k, ref=f"{f}:{ln(f, pat)}", mono_title=True, tsize=10.5, ssize=9.2, num=i + 1))
        if first_mid is None:
            first_mid = y2 + 31
        if i:
            b.append(arrow([(Mx + Mw / 2, y2 - 14), (Mx + Mw / 2, y2)]))
        y2 += hh + 14
    b.append(text(Mx + 4, y2 + 2, "repeat until Ctrl+C, duration, or failure", 9.5, "#1e3a8a", "600"))
    b.append(arrow([(cx + 83, cy - 28), (Mx, first_mid)], color="#2563eb", lab="pop", lx=Mx - 36, ly=first_mid - 6))
    # shutdown
    sy = 436
    b.append(f'<rect x="4" y="{sy - 14}" width="708" height="120" rx="10" fill="#fff7ed" stroke="#d97706" stroke-dasharray="6 4"/>')
    b.append(text(16, sy + 6, "Shutting down cleanly (Ctrl+C)", 12.5, "#92400e", "700"))
    sd = [("SIGINT", ["on_sigint() sets", "g_interrupted"]), ("loop ends", ["main thread leaves", "its while-loop"]), ("atomic_store(&stop,1)", ["listeners notice", "within 200 ms"]),
          ("plat_thread_join x2", ["wait for both", "threads to exit"]), ("pipeline_flush()", ["process every scan", "still waiting"])]
    for i, (t1, t2) in enumerate(sd):
        x0 = 14 + i * 140
        b.append(nb(x0, sy + 18, 128, 70, t1, t2, "net", tsize=10, ssize=9, mono_title=True))
        if i:
            b.append(arrow([(x0 - 12, sy + 53), (x0, sy + 53)]))
    wy = sy + 134
    b.append(text(8, wy, "Why two threads and a queue?", 12.5, "#0f172a", "700"))
    why = ["LiDAR sends about 750 packets a second. If the main thread were busy in ICP for 50 ms, the kernel's socket buffer could overflow and packets would vanish.",
           "The listener threads do almost nothing, so they always drain the socket; the ring buffer absorbs bursts while the main thread is busy.",
           "Arrival times are stamped in the listener, so slow processing never corrupts the clock sync that depends on them."]
    for i, t in enumerate(why):
        b.append(text(8, wy + 17 + i * 15, "- " + t, 9.6, "#334155"))
    return svg(720, wy + 70, "".join(b))


# ══ PAGE 4: pipeline_feed ═════════════════════════════════════════════════════
def page_feed():
    b = []
    cx = 360
    b.append(nb(cx - 150, 4, 300, 46, "pipeline_feed(p, stream, rx_s, payload, len)", ["one UDP datagram + its arrival time"], "net", ref=f"pipeline.c:{ln('pipeline.c', r'^void pipeline_feed')}", tsize=11.5, ssize=9.5, mono_title=True))
    b.append(diamond(cx, 94, 92, 24, "stream ?", ""))
    b.append(arrow([(cx, 50), (cx, 70)]))
    Lx, Rx, W = 20, 385, 315
    # lanes
    Y0 = 140
    b.append(arrow([(cx - 92, 94), (Lx + W / 2, 94), (Lx + W / 2, Y0)], lab="STREAM_LIDAR", lx=cx - 96, ly=88, anchor="end", color="#2563eb"))
    b.append(arrow([(cx + 92, 94), (Rx + W / 2, 94), (Rx + W / 2, Y0)], lab="STREAM_IMU", lx=cx + 96, ly=88, color="#16a34a"))
    lid = [
        ("on_lidar()", ["static, pipeline.c"], f"pipeline.c:{ln('pipeline.c', r'^static void on_lidar')}"),
        ("decode_lidar_packet()", ["1242 B -> up to 384 points,", "each with motor angle + time offset"], f"packets.c:{ln('packets.c', r'^int decode_lidar_packet')}"),
        ("clocksync_to_local()", ["packet time (LiDAR clock) -> PC clock"], f"timesync.c:{ln('timesync.c', r'^double clocksync_to_local')}"),
        ("times[i] = t_pkt + t_off_s[i]", ["every point gets its own firing time"], f"pipeline.c:{ln('pipeline.c', r'p->times.i. = ')}"),
        ("lidar_to_base()", ["sensor axes -> scanner base axes,", "spin each point by its motor angle"], f"packets.c:{ln('packets.c', r'^void lidar_to_base')}"),
        ("scan_assembler_add()", ["append to 3 parallel arrays (pts, times, motor)", "until 0.5 s of data has collected"], f"mapper.c:{ln('mapper.c', r'^int scan_assembler_add')}"),
    ]
    y = Y0
    hs = [34, 50, 38, 38, 50, 50]
    for i, ((n, s, ref), h) in enumerate(zip(lid, hs)):
        b.append(nb(Lx, y, W, h, n, s, "lidar", ref=ref, tsize=11.5, ssize=9.3, mono_title=True))
        if i:
            b.append(arrow([(Lx + W / 2, y - 12), (Lx + W / 2, y)]))
        y += h + 12
    ly_end = y
    imu = [
        ("on_imu()", ["static, pipeline.c"], f"pipeline.c:{ln('pipeline.c', r'^static void on_imu')}", 34),
        ("decode_imu_packet()", ["36 B -> seq, t_us, accel[3], gyro[3]"], f"packets.c:{ln('packets.c', r'^int decode_imu_packet')}", 38),
        ("clocksync_to_local()", ["Pi clock -> PC clock (+ imu_time_offset)"], f"timesync.c:{ln('timesync.c', r'^double clocksync_to_local')}", 38),
        ("imu_add_sample()", ["not ready: average 100 still samples", "ready: gravity-corrected gyro integration,", "append orientation to the history array"], f"imu.c:{ln('imu.c', r'^void imu_add_sample')}", 66),
    ]
    y = Y0
    for i, (n, s, ref, h) in enumerate(imu):
        b.append(nb(Rx, y, W, h, n, s, "imu", ref=ref, tsize=11.5, ssize=9.3, mono_title=True))
        if i:
            b.append(arrow([(Rx + W / 2, y - 12), (Rx + W / 2, y)]))
        y += h + 12
    ry_end = y
    # scan-complete diamond on lidar side
    dy = ly_end + 22
    b.append(arrow([(Lx + W / 2, ly_end - 12), (Lx + W / 2, dy - 24)]))
    b.append(diamond(Lx + W / 2, dy, 96, 24, "scan complete ?", "(0.5 s collected)"))
    b.append(arrow([(Lx + W / 2 + 96, dy), (Lx + W + 8, dy), (Lx + W + 8, dy + 40)], dashed=True, lab="no: wait", lx=Lx + W / 2 + 104, ly=dy - 6))
    py = dy + 40
    b.append(arrow([(Lx + W / 2, dy + 24), (Lx + W / 2, py)], lab="yes", lx=Lx + W / 2 + 8, ly=dy + 36))
    b.append(nb(Lx, py, W, 50, "pending_push()", ["ring buffer of up to 32 finished scans", "full? drop the OLDEST (dropped_no_imu++)"], "lidar", ref=f"pipeline.c:{ln('pipeline.c', r'^static void pending_push')}", tsize=11.5, ssize=9.3, mono_title=True))
    # join to drain
    dr = max(py + 50, ry_end) + 40
    b.append(arrow([(Lx + W / 2, py + 50), (Lx + W / 2, dr - 14), (cx - 30, dr - 14), (cx - 30, dr)]))
    b.append(arrow([(Rx + W / 2, ry_end - 12), (Rx + W / 2, dr - 14), (cx + 30, dr - 14), (cx + 30, dr)]))
    b.append(nb(cx - 190, dr, 380, 40, "drain(p, force = 0)", ["every call, after either stream: try to process waiting scans"], "map", ref=f"pipeline.c:{ln('pipeline.c', r'^static void drain')}", tsize=12, ssize=9.5, mono_title=True))
    # drain logic
    d0 = dr + 62
    b.append(arrow([(cx, dr + 40), (cx, d0 - 10)]))
    b.append(diamond(cx, d0 + 18, 150, 22, "oldest scan has IMU history?", "imu.ready  and  t_start >= first IMU time"))
    b.append(arrow([(cx - 150, d0 + 18), (60, d0 + 18), (60, d0 + 64)], dashed=True, lab="no", lx=cx - 156, ly=d0 + 12, anchor="end"))
    b.append(nb(8, d0 + 64, 200, 44, "scan_free + pending_pop", ["scan is unusable: skip it"], "net", tsize=10.5, ssize=9, mono_title=True))
    d1 = d0 + 76
    b.append(arrow([(cx, d0 + 40), (cx, d1 + 14)], lab="yes", lx=cx + 6, ly=d0 + 56))
    b.append(diamond(cx, d1 + 44, 150, 22, "IMU covers the scan end ?", "or timed out (1 s)  or  force"))
    b.append(arrow([(cx + 150, d1 + 44), (Rx + W - 4, d1 + 44), (Rx + W - 4, d1 + 84)], dashed=True, lab="no: return (wait)", lx=cx + 156, ly=d1 + 38))
    b.append(text(716, d1 + 100, "next datagram", 9.5, "#64748b", "400", "end"))
    b.append(text(716, d1 + 112, "calls drain again", 9.5, "#64748b", "400", "end"))
    d2 = d1 + 82
    b.append(arrow([(cx, d1 + 66), (cx, d2)], lab="yes", lx=cx + 6, ly=d1 + 80))
    b.append(nb(cx - 190, d2, 380, 50, "mapper_process(&p->mapper, scan, &p->imu, &p->last)", ["register the scan, update the map  (page 6)", "then scan_free(scan); pending_pop(p)"], "map", ref=f"mapper.c:{ln('mapper.c', r'^void mapper_process')}", tsize=11.5, ssize=9.5, mono_title=True))
    b.append(text(cx, d2 + 68, "then it loops:  while (p->pend_count > 0)  look at the next waiting scan", 10, "#92400e", "600", "middle"))
    return svg(720, d2 + 84, "".join(b))


# ══ PAGE 5: memory layout ═════════════════════════════════════════════════════
def page_memory():
    b = []
    b.append(text(8, 16, "Left: the one big Pipeline struct, drawn as nested boxes.   Right: the heap arrays its pointers lead to.", 10.5, "#475569"))
    px, py, pw = 8, 30, 400
    sizes = {"Pipeline": 30904}
    b.append(f'<rect x="{px}" y="{py}" width="{pw}" height="800" rx="10" fill="#f8fafc" stroke="#475569" stroke-width="2"/>')
    b.append(text(px + 12, py + 22, "Pipeline  (30,904 bytes, one xcalloc in pipeline_create)", 12, "#0f172a", "700"))
    fy = py + 36
    heap = []     # (y_center_of_pointer, label)

    def field(y, h, name, sub, kind, ptrs=()):
        nonlocal b
        b.append(nb(px + 12, y, pw - 24, h, name, sub, kind, tsize=11, ssize=9.2, mono_title=True))
        for (py_, lab) in ptrs:
            heap.append((y + py_, lab))
        return y + h + 8

    fy = field(fy, 44, "cfg  (PipelineConfig)", ["dist_unit, scan_period 0.5, use_imu, imu_wait_s 1.0, MapperConfig mapper"], "net")
    fy = field(fy, 44, "imu  (ImuOrientation, 224 B)", ["rot, bias, ready, R_bi ...   hist_t* hist_q*  -> 2 heap arrays"], "imu", [(30, ("imu", "hist_t[12001] doubles + hist_q[12001] Quats  = 480 KB"))])
    fy = field(fy, 40, "lidar_sync, imu_sync  (ClockSync, 56 B each)", ["wrap_us, epoch, last, offset, leak"], "lidar")
    fy = field(fy, 44, "assembler  (ScanAssembler, 72 B)", ["pts* t* m*  -> 3 parallel arrays, grown by xrealloc"], "lidar", [(30, ("asm", "pts / t / m arrays: a 0.5 s scan is about 145,000 points x (24+8+8) B = 5.8 MB"))])
    # mapper
    my = fy
    b.append(f'<rect x="{px + 12}" y="{my}" width="{pw - 24}" height="236" rx="8" fill="#fffbeb" stroke="#d97706" stroke-width="1.6"/>')
    b.append(text(px + 22, my + 17, "mapper  (Mapper, 560 B)", 11, "#0f172a", "700", mono=True))
    mfy = my + 24
    for name, sub, h, ptr in [
        ("cfg, T (Pose), v (Vec3), t_prev, R_imu_prev, n_scans", ["the SLAM state carried from scan to scan"], 40, None),
        ("map  (VoxelGrid, 32 B)", ["size 0.10 m, cap, used; cells* -> hash table"], 40, (28, ("map", "cells[]: VoxelCell 40 B each, kept <= half full (49,519 voxels need 131,072 slots = 5.2 MB)"))),
        ("target  (Target, 72 B)", ["pts, normals*, KdTree{ idx*, axis* }"], 40, (28, ("tgt", "local map copy + 1 normal per point + k-d tree index arrays"))),
        ("traj*, cov*", ["TrajEntry 112 B per scan; coverage bins"], 40, (28, ("traj", "traj[]: doubles in size when full (256, 512, ...)"))),
    ]:
        b.append(nb(px + 22, mfy, pw - 44, h, name, sub, "map", tsize=10, ssize=9, mono_title=True))
        if ptr:
            heap.append((mfy + ptr[0], ptr[1]))
        mfy += h + 6
    fy = my + 244
    fy = field(fy, 62, "pending[32]  (ring buffer of Scan, 1792 B)", ["each Scan (56 B): pts* times* motor* n rx_s t_start t_end", "pend_head, pend_count index the ring"], "lidar", [(34, ("pend", "up to 32 finished scans waiting, each owning 3 arrays"))])
    fy = field(fy, 44, "pkt  (LidarPacket, 15,368 B)", ["scratch space reused for every packet: pts[384], motor_rad[384], t_off_s[384]"], "lidar")
    fy = field(fy, 44, "base_pts[384], times[384], now, last, stats ...", ["more scratch space and counters"], "net")
    b = b  # (kept for clarity)
    # fix the outer rect height to content
    total_h = fy - py + 6
    b[1] = f'<rect x="{px}" y="{py}" width="{pw}" height="{total_h}" rx="10" fill="#f8fafc" stroke="#475569" stroke-width="2"/>'
    # heap column
    hx, hw = 470, 242
    b.append(text(hx, 38, "HEAP arrays (malloc / realloc)", 12, "#0f172a", "700"))
    last = 50
    for (yc, (_, lab)) in heap:
        yy = max(yc - 26, last)
        words, lines_, cur = lab.split(" "), [], ""
        for w_ in words:
            if len(cur) + len(w_) > 38:
                lines_.append(cur)
                cur = w_
            else:
                cur = (cur + " " + w_).strip()
        lines_.append(cur)
        hh = 14 + 12 * len(lines_) + 8
        b.append(f'<rect x="{hx}" y="{yy}" width="{hw}" height="{hh}" rx="5" fill="#ecfeff" stroke="#0891b2" stroke-width="1.4"/>')
        for i, t_ in enumerate(lines_):
            b.append(text(hx + 8, yy + 16 + i * 12, t_, 9.2, "#164e63"))
        b.append(f'<path d="M {px + pw - 16} {yc} L {hx} {yy + hh / 2}" stroke="#0891b2" stroke-width="1.4" fill="none" stroke-dasharray="3 3" marker-end="url(#ah)"/>')
        last = yy + hh + 10
    # stack/heap note
    ny = max(last, total_h + py) + 10
    b.append(text(8, ny + 6, "Rule of thumb: a struct holds a pointer (8 bytes); the pointed-to array lives on the heap and is freed by the matching *_free().", 10, "#475569"))
    b.append(text(8, ny + 21, "RxQueue (live mode) is a separate ~17 MB heap block made by rxq_init; it is declared 'static' so it is not on the stack.", 10, "#475569"))
    return svg(720, ny + 30, "".join(b), maxh=8.8)


# ══ PAGE 6: mapper_process ════════════════════════════════════════════════════
def page_mapper():
    b = []
    m = "mapper.c"
    X, W = 190, 330
    L = lambda pat, nth=0: f"L{ln(m, pat, nth)}"
    y = 2

    def step(title, subs, kind, ref, num=None, h=None):
        nonlocal y
        h = h or (26 + 13 * len(subs) + 10)
        b.append(nb(X, y, W, h, title, subs, kind, ref=ref, num=num, tsize=11, ssize=9.3, mono_title=True))
        yy = y
        y += h + 12
        return yy, h

    s0, h0 = step("0  keep ranges 0.8 .. 30 m", ["v3_norm(pt) in (min_range, max_range)", "fewer than min_points (200)? return ok = 0"], "net", L(r"keep only returns in the useful range"))
    b.append(arrow([(X + W / 2, s0 + h0), (X + W / 2, y)]))
    s1, h1 = step("1  predict", ["first scan: pose = identity, rotated so map z = up", "later: R = R_prev * (R_imu_prev^T * R_imu_now)", "      t = t_prev + v * dt        (dt limited to 0..1 s)"], "map", L(r"/\* 1\. predict"), num=1)
    b.append(arrow([(X + W / 2, s1 + h1), (X + W / 2, y)]))
    s2, h2 = step("2  deskew()", ["every point: rotate by IMU rotation between", "its own time and t_ref  (+ const-velocity shift)"], "map", L(r"/\* 2\. deskew"), num=2)
    b.append(arrow([(X + W / 2, s2 + h2), (X + W / 2, y)]))
    s3, h3 = step("thin the scan", ["VoxelGrid 0.15 m: keep one point per cube", "-> `src`: about 4,000 points to register"], "map", L(r"thin the scan to one point per voxel"))
    b.append(arrow([(X + W / 2, s3 + h3), (X + W / 2, y)]))
    s4, h4 = step("3  maybe_refresh_target()", ["every 2 scans: copy map points within 15 m,", "thin to 0.15 m, estimate normals, build k-d tree"], "map", L(r"maybe_refresh_target\(m, T_pred"), num=3)
    b.append(arrow([(X + W / 2, s4 + h4), (X + W / 2, y)]))
    s5, h5 = step("4  icp_register(src, target, T_pred)", ["3 stages x up to 8 iterations of point-to-plane ICP", "returns T, n_inliers, fraction (fitness), rmse   (page 7)"], "map", L(r"icp_register\(src\.p"), num=4)
    # decision
    dy = y + 34
    b.append(arrow([(X + W / 2, s5 + h5), (X + W / 2, dy - 34)]))
    b.append(diamond(X + W / 2, dy, 150, 34, "sanity checks pass ?", ""))
    for i, t in enumerate(["checks:", "inliers >= 150", "fitness >= 0.15", "rmse <= 0.10 m", "   (ignored while initializing)", "jump <= 0.5 m and <= 5 deg"]):
        b.append(text(4, dy - 22 + i * 12.5, t, 9.3, "#334155", "700" if i == 0 else "400"))
    # fail branch
    fx = 600
    b.append(arrow([(X + W / 2 + 150, dy), (fx, dy), (fx, dy + 30)], dashed=True, lab="no", lx=X + W / 2 + 156, ly=dy - 6))
    b.append(nb(fx - 64, dy + 30, 170, 104, "ok = 0  (LOST)", ["pose = prediction", "v *= 0.9;  lost_streak++", "trajectory entry saved", "map is NOT updated"], "net", tsize=11, ssize=9.3, ref=L(r"m->lost_streak\+\+"), mono_title=True))
    y = dy + 82
    b.append(arrow([(X + W / 2, dy + 34), (X + W / 2, y + 2)], lab="yes", lx=X + W / 2 + 6, ly=dy + 48))
    # we pushed text between; move y a bit
    y += 18
    s6, h6 = step("5  tilt_correct()", ["rotate roll/pitch 10% of the way so IMU 'up' = map +z"], "map", L(r"tilt_correct\(m, T_new"), num=5)
    b.append(arrow([(X + W / 2, s6 + h6), (X + W / 2, y)]))
    s7, h7 = step("update state", ["v = 0.5*v + 0.5*(dx/dt)   (0 while initializing)", "m->T, t_prev, R_imu_prev, traj[] += (t, T, ok)"], "net", L(r"m->traj\[m->traj_n\]\.t = t_ref"))
    b.append(arrow([(X + W / 2, s7 + h7), (X + W / 2, y)]))
    s8, h8 = step("add_to_map()  +  coverage bins", ["each deskewed point -> pose_apply -> voxelgrid_add", "mark motor angle bin (36 bins over 180 deg)"], "map", L(r"add_to_map\(m, pts_d"), num=6)
    b.append(arrow([(X + W / 2, s8 + h8), (X + W / 2, y)]))
    s9, h9 = step("fill *out, free temp arrays", ["PoseEstimate: t, T, ok, fitness, rmse, n_points"], "net", L(r"out->n_points = src\.n"))
    # side panel: carried state
    sx = 4
    b.append(nb(sx, 130, 168, 175, "State kept in Mapper", ["T  current pose", "v  velocity (map frame)", "t_prev, R_imu_prev", "map  VoxelGrid", "target  Target (k-d tree)", "traj[]  every pose so far", "cov[]  motor-angle bins"], "map", tsize=11, ssize=9.5))
    b.append(arrow([(sx + 168, 200), (X, 200)], dashed=True, color="#d97706"))
    b.append(nb(sx, 330, 168, 96, "Initializing phase", ["until 90% of the 180 deg", "motor sweep is seen: icp", "sigma_t = 0.02 m pins the", "position (do not move!)"], "net", tsize=11, ssize=9.5))
    return svg(720, y + 70, "".join(b))


# ══ PAGE 7: ICP ═══════════════════════════════════════════════════════════════
def page_icp():
    b = []
    first, lines = block("icp.c", r"for \(int stage = 0; stage < prm->n_stages", r"if \(n_ok < 30\) break;")
    lines = [t for t in lines]
    b.append(text(8, 14, "icp_register() in src/icp.c : three nested loops", 12.5, "#0f172a", "700"))
    # nested loop boxes
    b.append(f'<rect x="8" y="26" width="700" height="520" rx="12" fill="#fffbeb" stroke="#d97706" stroke-width="1.8"/>')
    b.append(text(20, 46, "for stage in 0..2     (correspondence distance md = 0.6 m, then 0.3 m, then 0.15 m: coarse to fine)", 11.5, "#92400e", "700"))
    b.append(f'<rect x="20" y="58" width="676" height="476" rx="10" fill="#fef3c7" stroke="#d97706" stroke-width="1.5"/>')
    b.append(text(32, 78, "for iter in 0..7     (stop early when the update is tiny: |dt| < 1e-4 m and |dr| < 1e-5 rad)", 11, "#92400e", "700"))
    b.append(f'<rect x="32" y="90" width="652" height="190" rx="8" fill="#fff" stroke="#d97706" stroke-width="1.3"/>')
    b.append(text(44, 108, "for each source point i      (~4,000 points)   : build the 6x6 system  A x = b", 11, "#92400e", "700"))
    boxes = [
        ("pw = R p + t", ["move the scan point", "into map coordinates"], "net", 44),
        ("kd_nearest(pw, md)", ["closest map point q_j", "none within md? skip"], "map", 190),
        ("r = n_j . (pw - q_j)", ["signed distance to the", "map surface's plane"], "map", 336),
        ("J, w", ["J = [ p x n_b ; n_b ]", "Huber weight w"], "map", 482),
    ]
    for t, s, k, x in boxes:
        b.append(nb(x, 120, 138, 58, t, s, k, tsize=10.5, ssize=9, mono_title=True))
    for i in range(3):
        b.append(arrow([(boxes[i][3] + 138, 149), (boxes[i + 1][3], 149)]))
    b.append(nb(44, 196, 594, 70, "accumulate:   A += w * J * J^T        b -= w * J * r", ["A is 6x6 (upper triangle only, mirrored afterwards).  Row/column order: rotation x y z, translation x y z.",
                                                                                                "w = 1/sigma_d^2 (sigma_d = 5 cm), scaled down by huber_k/|r| when |r| > 10 cm so outliers count less."], "map", tsize=11, ssize=9.2, mono_title=True))
    b.append(arrow([(361, 280), (361, 296)]))
    steps = [
        ("n_ok < 30 ?  -> break", ["too little overlap at this distance: go to the next stage"], "net"),
        ("add soft priors to A and b", ["pull toward the prediction:  1/sigma_r^2 (0.5 deg) on rotation,  1/sigma_t^2 (0.3 m) on translation"], "net"),
        ("lin_solve(A, b, 6)", ["Gaussian elimination -> x = [ d_rot (3) , d_trans (3) ]"], "map"),
        ("update the pose", ["t = t + R * d_trans          R = R * exp(d_rot)       (rotation vector -> matrix)"], "map"),
    ]
    y = 296
    for i, (t, s, k) in enumerate(steps):
        b.append(nb(44, y, 612, 46, t, s, k, tsize=11, ssize=9.5, mono_title=True))
        if i:
            b.append(arrow([(350, y - 12), (350, y)]))
        y += 58
    # after loops
    b.append(arrow([(361, 546), (361, 562)]))
    b.append(nb(8, 562, 700, 66, "after the loops: statistics at the tightest distance", ["re-run kd_nearest for every source point: n_inliers = how many found a neighbour,",
                                                                                          "rmse = sqrt(mean(r^2)),  fraction = n_inliers / n_src   ->  returned as IcpResult { T, n_inliers, rmse, fraction }"], "out", tsize=11.5, ssize=9.5, ref=f"icp.c:{ln('icp.c', r'^IcpResult icp_register')}"))
    # what normals are
    b.append(text(8, 660, "Where the map's normals n_j come from  (estimate_normal, run once per target rebuild):", 11.5, "#0f172a", "700"))
    nsteps = [("kd_knn_radius", ["up to 30 neighbours", "within 0.45 m"]), ("covariance", ["3x3 matrix of how the", "neighbours spread"]), ("sym3_eigen", ["axis of LEAST spread", "= surface normal"])]
    for i, (t, s) in enumerate(nsteps):
        x = 8 + i * 238
        b.append(nb(x, 672, 210, 56, t, s, "map", tsize=11, ssize=9.5, mono_title=True))
        if i:
            b.append(arrow([(x - 28, 700), (x, 700)]))
    return svg(720, 740, "".join(b))


# ══ PAGE 8: k-d tree and voxel hash ═══════════════════════════════════════════
def kd_toy_figure():
    rng = np.random.default_rng(4)
    pts = rng.uniform(0, 10, (14, 2))
    fig_, ax = plt.subplots(1, 2, figsize=(7.4, 3.3), gridspec_kw={"wspace": 0.15})
    idx = list(range(len(pts)))
    segs = []

    def build(ids, box, depth, order):
        if len(ids) == 0:
            return
        x0, x1, y0, y1 = box
        ex, ey = (max(pts[i][0] for i in ids) - min(pts[i][0] for i in ids)), (max(pts[i][1] for i in ids) - min(pts[i][1] for i in ids))
        axis = 0 if ex >= ey else 1
        ids = sorted(ids, key=lambda i: pts[i][axis])
        mid = len(ids) // 2
        p = pts[ids[mid]]
        order.append(ids[mid])
        if axis == 0:
            segs.append(((p[0], p[0]), (y0, y1), depth))
            build(ids[:mid], (x0, p[0], y0, y1), depth + 1, order)
            build(ids[mid + 1:], (p[0], x1, y0, y1), depth + 1, order)
        else:
            segs.append(((x0, x1), (p[1], p[1]), depth))
            build(ids[:mid], (x0, x1, y0, p[1]), depth + 1, order)
            build(ids[mid + 1:], (x0, x1, p[1], y1), depth + 1, order)

    order = []
    build(idx, (0, 10, 0, 10), 0, order)
    ax[0].scatter(pts[:, 0], pts[:, 1], c="#2563eb", s=26, zorder=3)
    cols = ["#dc2626", "#d97706", "#16a34a", "#7c3aed", "#0891b2"]
    for xs, ys, d in segs:
        ax[0].plot(xs, ys, color=cols[min(d, 4)], lw=2.2 - 0.35 * d)
    ax[0].set_title("Build: split on the widest axis at the median\n(thick red = first cut, thinner = later cuts)", fontsize=9)
    ax[0].set_xlim(0, 10); ax[0].set_ylim(0, 10); ax[0].set_aspect("equal"); ax[0].grid(False)
    # nearest neighbour query
    q = np.array([6.2, 3.3])
    d = np.hypot(*(pts - q).T)
    j = int(np.argmin(d))
    ax[1].scatter(pts[:, 0], pts[:, 1], c="#94a3b8", s=26, zorder=3)
    for xs, ys, dd in segs:
        ax[1].plot(xs, ys, color="#cbd5e1", lw=1)
    ax[1].scatter(*q, marker="*", s=170, c="#dc2626", zorder=5)
    ax[1].scatter(*pts[j], c="#16a34a", s=60, zorder=4)
    ax[1].add_patch(plt.Circle(q, d[j], fill=False, ec="#dc2626", ls="--"))
    ax[1].set_title("Query: go to the query's side first, then only cross\na cut if the circle (best so far) reaches over it", fontsize=9)
    ax[1].set_xlim(0, 10); ax[1].set_ylim(0, 10); ax[1].set_aspect("equal"); ax[1].grid(False)
    for a in ax:
        a.set_xticks([]); a.set_yticks([])
    return fig(fig_)


def page_kd_voxel():
    # replicate pointcloud.c's key + slot arithmetic exactly (64-bit unsigned wraparound)
    CELL_BITS = 21
    MASK = (1 << CELL_BITS) - 1
    OFF = 1 << (CELL_BITS - 1)

    def key(p, size):
        ix, iy, iz = (int(np.floor(c / size)) + OFF for c in p)
        return (ix & MASK) | ((iy & MASK) << CELL_BITS) | ((iz & MASK) << (2 * CELL_BITS))

    def slot(k, cap):
        h = (k * 0x9E3779B97F4A7C15) & 0xFFFFFFFFFFFFFFFF
        h ^= h >> 32
        return h & (cap - 1)

    pts = [(1.234, 0.871, 0.456), (1.251, 0.893, 0.402), (1.262, 0.860, 0.431), (-0.35, 2.02, 1.10), (3.07, 1.44, 0.20)]
    cap = 16
    table = {}
    rows = []
    for p in pts:
        k = key(p, 0.10)
        cube = tuple(int(np.floor(c / 0.10)) for c in p)
        s = slot(k, cap)
        probes = 0
        while s in table and table[s][0] != k:
            s = (s + 1) & (cap - 1)
            probes += 1
        merged = s in table
        if not merged:
            table[s] = [k, 0]
        table[s][1] += 1
        rows.append((p, cube, k, s, probes, merged))
    b = []
    b.append(text(8, 16, "A.  Voxel hash  (pointcloud.c: cube_key, find_slot, voxelgrid_add) - real numbers from the same formulas", 11.5, "#0f172a", "700"))
    hdr = ["point (m)", "cube index  floor(p/0.1)", "packed key (63-bit)", "slot (of 16)", "result"]
    xs = [8, 150, 300, 470, 545]
    for x, h in zip(xs, hdr):
        b.append(text(x, 38, h, 9.5, "#475569", "700"))
    for i, (p, cube, k, s, probes, merged) in enumerate(rows):
        y = 56 + i * 20
        b.append(f'<rect x="4" y="{y - 13}" width="712" height="19" fill="{"#f8fafc" if i % 2 == 0 else "#fff"}"/>')
        b.append(text(8, y, f"({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})", 9.5, "#0f172a", mono=True))
        b.append(text(150, y, str(cube), 9.5, "#0f172a", mono=True))
        b.append(text(300, y, str(k), 9.5, "#0f172a", mono=True))
        b.append(text(470, y, f"{s}" + (f"  (+{probes} probe)" if probes else ""), 9.5, "#0f172a", mono=True))
        b.append(text(545, y, "added to existing voxel" if merged else "new voxel", 9.5, "#16a34a" if merged else "#2563eb", "700"))
    # table picture
    ty = 56 + len(rows) * 20 + 14
    cw = 43
    b.append(text(8, ty, "The hash table (cap = 16, always a power of two so `& (cap-1)` works as modulo):", 10, "#334155", "600"))
    for i in range(cap):
        x = 8 + i * (cw + 0.5)
        filled = i in table
        b.append(f'<rect x="{x}" y="{ty + 8}" width="{cw}" height="46" fill="{"#fef3c7" if filled else "#f1f5f9"}" stroke="{"#d97706" if filled else "#cbd5e1"}"/>')
        b.append(text(x + cw / 2, ty + 20, str(i), 8.5, "#94a3b8", "400", "middle"))
        if filled:
            b.append(text(x + cw / 2, ty + 34, f"n={table[i][1]}", 9.5, "#92400e", "700", "middle"))
            b.append(text(x + cw / 2, ty + 47, "sum, key", 8, "#92400e", "400", "middle"))
    b.append(text(8, ty + 72, "Each cell stores key, sx, sy, sz (running sums) and count. At the end the voxel's point = sum / count (voxelgrid_to_cloud).", 9.8, "#475569"))
    b.append(text(8, ty + 86, "When more than half full, table_grow() doubles the table and re-inserts every key (find_slot again, since cap changed).", 9.8, "#475569"))
    # kd part
    ky = ty + 108
    b.append(text(8, ky, "B.  k-d tree  (kdtree.c: build_range with select_kth, then nn_search)  - toy 2D example, real algorithm idea", 11.5, "#0f172a", "700"))
    return svg(720, ky + 8, "".join(b)), kd_toy_figure()


# ══ PAGE 9: IMU and clock sync ════════════════════════════════════════════════
def clock_figure():
    f = open(os.path.join(HERE, "data", "sim.rec"), "rb").read()
    o = 10
    lid = []
    while o < len(f):
        st = f[o]
        rx, = struct.unpack_from("<d", f, o + 1)
        L, = struct.unpack_from("<H", f, o + 9)
        if st == 0:
            ts, = struct.unpack_from("<I", f, o + 11 + 1236)
            lid.append((rx, ts))
        o += 11 + L
    wrap, leak = 3_600_000_000, 2e-4
    epoch, last, has_last = 0, 0, False
    offset, has_off = 0.0, False
    raws, offs = [], []
    wraps = []
    for rx, ts in lid[:9000]:
        remote = ts
        half = wrap / 2
        ep = epoch
        if not has_last:
            last, has_last = remote, True
        else:
            d = remote - last
            if d < -half:
                epoch += 1
                ep = epoch
                last = remote
                wraps.append(rx)
            elif d > half:
                ep = epoch - 1
            else:
                last = remote
        remote += ep * wrap
        rs = remote * 1e-6
        raw = rx - rs
        if not has_off or raw < offset:
            offset, has_off = raw, True
        else:
            offset += (raw - offset) * leak
        raws.append(raw)
        offs.append(offset)
    t = np.array([r for r, _ in lid[:9000]]) - lid[0][0]
    raws = np.array(raws); offs = np.array(offs)
    fig_, ax = plt.subplots(1, 2, figsize=(7.4, 2.6), gridspec_kw={"wspace": 0.3})
    ax[0].plot(t, (raws - raws.min()) * 1000, ".", ms=1.2, color="#93c5fd", label="raw: rx - packet time (includes network delay)")
    ax[0].plot(t, (offs - raws.min()) * 1000, color="#dc2626", lw=1.8, label="tracked offset (lowest delay, creeping up)")
    ax[0].set_xlabel("time (s)"); ax[0].set_ylabel("ms"); ax[0].set_title("clocksync_to_local: finding the clock offset", fontsize=9)
    ax[0].legend(fontsize=6.8, frameon=False, loc="upper right")
    raw_ts = np.array([ts for _, ts in lid[:9000]]) * 1e-6
    ax[1].plot(t, raw_ts, color="#2563eb", lw=1.4)
    ax[1].set_title("LiDAR footer timestamp (µs->s): wraps at the hour", fontsize=9)
    ax[1].set_xlabel("time (s)"); ax[1].set_ylabel("seconds since top of hour")
    for w in wraps:
        ax[1].axvline(w - lid[0][0], color="#dc2626", ls="--", lw=1)
        ax[1].text(w - lid[0][0], 1800, " wrap -> epoch++", color="#dc2626", fontsize=7)
    return fig(fig_)


def page_imu_clock():
    b = []
    # left: imu_add_sample flow
    X, W = 4, 340
    b.append(text(X, 14, "imu_add_sample()   (src/imu.c)", 12.5, "#166534", "700"))
    y = 24
    seq = [
        ("rotate sample into base axes", ["a = R_bi * accel ;   w = R_bi * gyro (deg/s -> rad/s)"], "imu", None),
        ("ready ?   no -> init_step()", ["average 100 samples while still (|w| < 15 deg/s):", "bias = mean gyro ;  rot = tilt from mean gravity ; ready = 1"], "imu", ln("imu.c", r"^static void init_step")),
        ("dt = t - last_t  (cap 0.2 s)", ["ignore out-of-order samples (dt <= 0)"], "imu", ln("imu.c", r"double dt = t - imu->last_t")),
        ("wc = w - bias", ["the gyro's rotation rate, offset removed"], "imu", ln("imu.c", r"Vec3 wc = v3_sub")),
        ("| |a| - g | < 1.5 ?  trust accel", ["wc += kp * cross(up_measured, up_predicted)", "(spin the estimate toward where gravity says 'up' is)"], "imu", ln("imu.c", r"wc = v3_add\(wc")),
        ("looks perfectly still ?  refine bias", ["|w - bias| < 1 deg/s and | |a| - g | < 0.3:", "bias += 0.002 * (w - bias)"], "imu", ln("imu.c", r"imu->bias = v3_add\(imu->bias")),
        ("rot = rot * exp(wc * dt)", ["quat_from_rotvec, quat_mul, quat_normalize"], "imu", ln("imu.c", r"imu->rot = quat_normalize")),
        ("push_history(t)", ["append (t, rot) to hist_t[] / hist_q[]", "(12 000 entries = 2 min; drops 1000 oldest when full)"], "imu", ln("imu.c", r"^static void push_history")),
    ]
    for i, (t, s, k, line) in enumerate(seq):
        h = 24 + 13 * len(s) + 8
        b.append(nb(X, y, W, h, t, s, k, ref=f"imu.c:{line}" if line else None, tsize=10.5, ssize=9, mono_title=True, num=i + 1))
        if i:
            b.append(arrow([(X + W / 2, y - 10), (X + W / 2, y)]))
        y += h + 10
    ly = y
    # right: imu_rotation_at picture
    Rx, Rw = 366, 350
    b.append(text(Rx, 14, "imu_rotation_at(t)  (used by deskew and the pose prediction)", 12, "#166534", "700"))
    # timeline of samples
    ty = 70
    b.append(f'<line x1="{Rx}" y1="{ty}" x2="{Rx + Rw}" y2="{ty}" stroke="#475569" stroke-width="2"/>')
    xs = [Rx + 16 + i * 40 for i in range(8)]
    for i, x in enumerate(xs):
        b.append(f'<line x1="{x}" y1="{ty - 8}" x2="{x}" y2="{ty + 8}" stroke="#16a34a" stroke-width="2"/>')
        b.append(text(x, ty + 22, f"q{i}", 9.5, "#166534", "700", "middle"))
    qx = (xs[4] + xs[5]) / 2 + 9
    b.append(f'<line x1="{qx}" y1="{ty - 30}" x2="{qx}" y2="{ty + 8}" stroke="#dc2626" stroke-width="2" stroke-dasharray="4 3"/>')
    b.append(text(qx, ty - 36, "query time t", 10, "#dc2626", "700", "middle"))
    for i_, t_ in enumerate(["hist_t[] is sorted, so a binary search finds the two samples", "around t in ~14 steps (12 000 entries), then quat_slerp blends",
                             "q4 and q5 by frac = (t - t4) / (t5 - t4). Before the first or", "after the last sample it clamps (never extrapolates)."]):
        b.append(text(Rx, ty + 44 + i_ * 12.5, t_, 9.5, "#334155"))
    b.append(text(Rx, ty + 100, "while (hi - lo > 1) { mid = lo + (hi-lo)/2;", 8.4, "#0f172a", mono=True))
    b.append(text(Rx, ty + 111, "    if (hist_t[mid] <= t) lo = mid; else hi = mid; }", 8.4, "#0f172a", mono=True))
    b.append(text(Rx + Rw, ty + 111, f"imu.c:{ln('imu.c', r'^Quat imu_rotation_at')}", 9, "#16a34a", "400", "end", True))
    # clock sync flow
    cy = ty + 140
    b.append(text(Rx, cy, "clocksync_to_local()   (src/timesync.c)", 12.5, "#1e3a8a", "700"))
    cs = [("unwrap (LiDAR only)", ["footer counts µs since the top of the hour. A jump back", "by > half an hour = wrapped: epoch++ ;  a late packet from", "before the wrap uses epoch-1"], ln("timesync.c", r"timestamp wrapped")),
          ("raw = rx_s - remote_s", ["offset implied by THIS packet (includes network delay)"], ln("timesync.c", r"double raw = rx_s")),
          ("offset = min(raw)", ["smaller raw = less delayed: trust at once;", "otherwise creep up by leak = 2e-4 per packet"], ln("timesync.c", r"cs->offset \+= ")),
          ("return remote_s + offset", ["packet time on the PC's clock"], ln("timesync.c", r"return remote_s"))]
    yy = cy + 10
    for i, (t, s, line) in enumerate(cs):
        h = 22 + 13 * len(s) + 8
        b.append(nb(Rx, yy, Rw, h, t, s, "lidar", ref=f"timesync.c:{line}", tsize=10.5, ssize=9, mono_title=True))
        if i:
            b.append(arrow([(Rx + Rw / 2, yy - 10), (Rx + Rw / 2, yy)]))
        yy += h + 10
    return svg(720, max(ly, yy) + 4, "".join(b)), clock_figure()


# ══ PAGE 10: function index ═══════════════════════════════════════════════════
def func_index():
    defs = {}
    pat = re.compile(r"^(static\s+)?(?:inline\s+)?(?:const\s+)?[A-Za-z_][\w \*]*?\b(\w+)\(")
    for f in sorted(FILES):
        if not f.endswith(".c"):
            continue
        items = []
        for i, t in enumerate(FILES[f]):
            if not t or t[0] in " \t#/*}{" or t.startswith(("typedef", "return", "struct", "static const", "static int g_", "static volatile")):
                continue
            if t.rstrip().endswith(";"):
                continue
            m = pat.match(t)
            if not m:
                continue
            name = m.group(2)
            if name in ("if", "for", "while", "switch", "sizeof"):
                continue
            items.append((name, i + 1, bool(m.group(1))))
        merged = {}
        for name, l, st in items:        # platform.c has a Windows and a POSIX copy of many functions
            if name in merged:
                merged[name][1] = f"{merged[name][1]}/{l}"
            else:
                merged[name] = [name, str(l), st]
        items = [tuple(v) for v in merged.values()]
        defs[f] = items
    return defs


def page_index():
    defs = func_index()
    roles = {
        "mobile_scan.c": "program entry: options, live and replay loops",
        "pipeline.c": "glue between streams and the mapper",
        "mapper.c": "scan assembly, prediction, deskew, registration, map",
        "icp.c": "point-to-plane ICP and surface normals",
        "kdtree.c": "k-d tree build + nearest-neighbour search",
        "pointcloud.c": "growable point list and voxel hash grid",
        "imu.c": "gyro + gravity orientation filter, history lookup",
        "timesync.c": "device-clock to PC-clock conversion",
        "packets.c": "decode LiDAR and IMU datagrams; frame change",
        "rxqueue.c": "mutex + condvar ring buffer between threads",
        "recording.c": "raw datagram recorder / replayer",
        "output.c": "LAS, PLY, TUM file writers",
        "slam_math.c": "vectors, matrices, quaternions, solvers",
        "platform.c": "OS wrappers: threads, sockets, clock",
    }
    rows = []
    for f, items in defs.items():
        if not items:
            continue
        li = "".join(f'<span class="fn{" st" if st else ""}">{esc(n)}<i>{l}</i></span>' for n, l, st in items)
        rows.append(f'<tr><td class="fl"><b>{f}</b><br><span class="rl">{nlines(f)} lines<br>{esc(roles.get(f, ""))}</span></td><td>{li}</td></tr>')
    return '<table class="idx">' + "".join(rows) + '</table><p class="legend"><span class="fn">public</span> <span class="fn st">static (private to its file)</span> &nbsp; small number = line in the file. platform.c holds two copies of most functions (Windows and POSIX), shown as two line numbers.</p>'


# ══ assemble ══════════════════════════════════════════════════════════════════
CSS = f"""
@page {{ size: Letter; margin: 0.4in 0.45in; }}
body {{ font-family: {FONT}; color:#0f172a; margin:0; font-size:10pt; line-height:1.35; }}
section.page {{ page-break-after: always; break-after: page; }}
section.page:last-child {{ page-break-after: auto; break-after: auto; }}
h2 {{ font-size:15pt; margin:0 0 2px 0; color:#1e3a8a; }}
p.sub {{ margin:0 0 6px 0; color:#475569; font-size:9.5pt; }}
.note {{ background:#f1f5f9; border-left:4px solid #64748b; padding:4px 9px; margin:6px 0; font-size:9pt; }}
.note.good {{ background:#f0fdf4; border-color:#16a34a; }}
code {{ font-family: Consolas, monospace; background:#f1f5f9; padding:0 3px; border-radius:3px; font-size:9pt; }}
table.idx {{ border-collapse:collapse; width:100%; font-size:7.5pt; }}
table.idx td {{ border-top:1px solid #e2e8f0; padding:2px 5px; vertical-align:top; }}
td.fl {{ width:150px; }} .rl {{ color:#64748b; font-size:7.5pt; }}
.fn {{ display:inline-block; font-family:Consolas,monospace; background:#e0e7ff; color:#1e3a8a; border-radius:3px; padding:0 3px; margin:0 2px 1px 0; font-size:7.5pt; }}
.fn.st {{ background:#f1f5f9; color:#475569; }}
.fn i {{ font-style:normal; color:#94a3b8; margin-left:4px; font-size:7pt; }}
p.legend {{ font-size:8.5pt; color:#475569; }}
"""


def page(title, sub, body):
    return f'<section class="page"><h2>{title}</h2><p class="sub">{sub}</p>{body}</section>'


def main():
    pages = []
    pages.append(page("The code map: 14 files in layers", "Which file does what, and who uses whom. Every box is one .c/.h pair in <code>src/</code>; line counts are read from the files.", page_layers()))
    pages.append(page("From main() to the exit", "The whole program, top to bottom. Left: <code>main()</code> copied verbatim from the source. Right: the same steps as a flow chart, each with the file and line where that function lives.", page_main()))
    pages.append(page("Live mode: threads and the queue", "Two small listener threads catch UDP packets as fast as they come; the main thread does the heavy work. A ring buffer connects them.", page_live()))
    pages.append(page("One datagram's journey: pipeline_feed()", "What happens to every single UDP packet. LiDAR packets (blue) and IMU packets (green) take different paths, then meet in <code>drain()</code>.", page_feed()))
    pages.append(page("What lives in memory", "The Pipeline struct and the heap arrays it owns, with real sizes (measured on a 64-bit build).", page_memory()))
    pages.append(page("mapper_process(): one scan, step by step", "The heart of the SLAM. Numbers (0.8 m, 0.5 m, 10%...) are the real defaults from <code>mapper_config_default()</code>.", page_mapper()))
    pages.append(page("Inside icp_register()", "Registration is three nested loops that repeatedly solve a small 6x6 linear system.", page_icp()))
    vs, kdf = page_kd_voxel()
    pages.append(page("Two data structures that make it fast", "The voxel hash grid (map storage) and the k-d tree (nearest-neighbour search inside ICP).", vs + kdf +
                      '<div class="note good">Voxel hash: finding a cube is O(1). k-d tree: the local map has roughly 12,000 points, so the tree is about 14 levels deep and a lookup visits tens of nodes instead of 12,000. ICP does up to 4,000 x 8 x 3 of these lookups per scan.</div>'))
    ic, cf = page_imu_clock()
    pages.append(page("IMU orientation and clock sync", "How the program knows which way it is pointing, and how two unsynchronised clocks are lined up.", ic + cf))
    pages.append(page("Function index: where to find everything", "Every function in the program, by file, with its line number. Use it with the flow charts to jump straight to the code.", page_index()))
    doc = f'<!doctype html><html><head><meta charset="utf-8"><title>Code map</title><style>{CSS}</style></head><body>{"".join(pages)}</body></html>'
    os.makedirs(OUT, exist_ok=True)
    hp, pp = os.path.join(OUT, "10_code_map.html"), os.path.join(OUT, "10_code_map.pdf")
    open(hp, "w", encoding="utf-8").write(doc)
    subprocess.run([find_browser(), "--headless=new", "--disable-gpu", "--no-pdf-header-footer", f"--print-to-pdf={pp}",
                    "file:///" + hp.replace("\\", "/")], check=True, capture_output=True, timeout=180)
    os.remove(hp)
    print("wrote", pp)


if __name__ == "__main__":
    main()
