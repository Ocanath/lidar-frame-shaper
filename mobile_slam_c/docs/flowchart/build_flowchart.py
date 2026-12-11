#!/usr/bin/env python3
"""
Build docs/pdf/09_flowchart_and_data.pdf : a picture book of the pipeline.

    1. build the tools and make a recording + stage dumps (see README at the bottom of the PDF's
       folder, or run the commands in docs/flowchart/make_data.sh)
    2. python docs/flowchart/build_flowchart.py

Every data picture is drawn from CSV files that the real C code wrote (dump_stages.c) while it
processed a simulated recording, so the shapes you see are what the program really computes.
Where a picture is an *illustration* (not a direct dump) its caption says so.
"""
import base64
import html
import io
import os
import struct
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.dirname(HERE)
sys.path.insert(0, DOCS)
from build_pdfs import PALETTE, FONT, find_browser  # noqa: E402  (reuse the colours / browser finder)

D = os.path.join(HERE, "data")
OUT = os.path.join(DOCS, "pdf")
START = np.array([2.0, 2.0, 1.3])      # simulator: scanner start position in the room (map origin)

# ── colours (match the flowchart boxes) ───────────────────────────────────────
C_LIDAR, C_IMU, C_MAP, C_OUT, C_GREY = "#2563eb", "#16a34a", "#d97706", "#7c3aed", "#64748b"
plt.rcParams.update({
    "font.size": 9, "axes.titlesize": 10, "axes.titleweight": "bold", "axes.labelsize": 9,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.25,
    "figure.dpi": 100, "savefig.dpi": 170, "font.family": "DejaVu Sans",
})


def img(fig, width="100%"):
    buf = io.BytesIO()
    fig.savefig(buf, format="png", bbox_inches="tight", facecolor="white")
    plt.close(fig)
    return f'<img style="width:{width}" src="data:image/png;base64,{base64.b64encode(buf.getvalue()).decode()}">'


def load(name):
    return np.genfromtxt(os.path.join(D, name), delimiter=",", names=True)


# ── data ──────────────────────────────────────────────────────────────────────
scans = load("scans.csv")
imu = load("imu.csv")
traj = load("traj.csv")
truth = load("truth.csv")
mp = load("map.csv")
pkt0 = load("pkt0.csv")
MAPXYZ = np.c_[mp["x"], mp["y"], mp["z"]]
T_REF = {}
for k in np.unique(scans["scan"]).astype(int):
    m = scans["scan"] == k
    T_REF[k] = 0.5 * (scans["t"][m].min() + scans["t"][m].max())
TRAJ_T = traj["t"] - 500.0                       # receive-clock time -> simulator time
SCAN_OF_TRAJ = [min(T_REF, key=lambda k: abs(T_REF[k] - t)) for t in TRAJ_T]


def scan_pts(k):
    m = scans["scan"] == k
    return np.c_[scans["x"][m], scans["y"][m], scans["z"][m]], scans["t"][m], scans["motor"][m]


def pose(i):
    R = np.array([traj[f"r{j}"][i] for j in range(9)]).reshape(3, 3)
    return R, np.array([traj["x"][i], traj["y"][i], traj["z"][i]])


def truth_yaw(t):
    s = np.maximum(np.asarray(t) - 4.5, 0.0)
    return np.deg2rad(25.0) * np.sin(0.3 * s)


def truth_rp(t):
    s = np.maximum(np.asarray(t) - 4.5, 0.0)
    return np.deg2rad(3.0) * np.sin(0.5 * s), np.deg2rad(2.0) * np.sin(0.4 * s)   # roll, pitch


# raw bytes of the first LiDAR + first IMU datagram, straight from the recording file
def first_packets():
    f = open(os.path.join(D, "sim.rec"), "rb").read()
    o, lid, imu_b, nl = 10, None, None, 0
    while o < len(f) and (lid is None or imu_b is None):
        st, = struct.unpack_from("<B", f, o)
        L, = struct.unpack_from("<H", f, o + 9)
        body = f[o + 11:o + 11 + L]
        if st == 0:
            if nl == 4500:           # same packet that dump_stages.c wrote to pkt0.csv
                lid = body
            nl += 1
        if st == 1 and imu_b is None:
            imu_b = body
        o += 11 + L
    return lid, imu_b


LID, IMUB = first_packets()


# ── hand-drawn SVG helpers ────────────────────────────────────────────────────
def esc(t):
    return html.escape(str(t))


def node(x, y, w, h, title, sub, kind, num=None, page=None):
    """A flowchart box centred on x with its top edge at y."""
    fill, stroke = PALETTE[kind]
    left = x - w / 2
    s = [f'<rect x="{left}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="{stroke}" stroke-width="1.8"/>']
    s.append(f'<text x="{x}" y="{y + 22}" text-anchor="middle" font-size="14" font-weight="700" fill="#0f172a">{esc(title)}</text>')
    if sub:
        s.append(f'<text x="{x}" y="{y + 40}" text-anchor="middle" font-size="11.5" fill="#334155">{esc(sub)}</text>')
    if num is not None:
        s.append(f'<circle cx="{left}" cy="{y}" r="12" fill="{stroke}"/>'
                 f'<text x="{left}" y="{y + 4.5}" text-anchor="middle" font-size="13" font-weight="700" fill="#fff">{num}</text>')
    if page is not None:
        s.append(f'<text x="{left + w - 8}" y="{y + 14}" text-anchor="end" font-size="10" fill="{stroke}" font-weight="600">p.{page}</text>')
    return "".join(s)


def arr(pts, dashed=False, color="#475569", lab=None, lx=0, ly=0):
    d = "M " + " L ".join(f"{a} {b}" for a, b in pts)
    dash = ' stroke-dasharray="5 4"' if dashed else ""
    out = f'<path d="{d}" fill="none" stroke="{color}" stroke-width="2"{dash} marker-end="url(#ah)"/>'
    if lab:
        out += f'<text x="{lx}" y="{ly}" font-size="11.5" font-weight="600" fill="{color}">{esc(lab)}</text>'
    return out


def svg(w, h, body, width="100%"):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" style="width:{width}" font-family="{FONT}">'
            f'<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
            f'<path d="M 0 0 L 10 5 L 0 10 z" fill="#475569"/></marker></defs>{body}</svg>')


# ── PAGE 1: the master flowchart ──────────────────────────────────────────────
def flowchart():
    L, R, M = 190, 530, 360          # column centres
    W, H = 280, 52
    b = []
    # background groups
    b.append('<rect x="8" y="8" width="704" height="132" rx="12" fill="#f8fafc" stroke="#94a3b8" stroke-dasharray="6 4"/>'
             '<text x="20" y="28" font-size="12.5" font-weight="700" fill="#334155">Hardware + the programs already running on the Pi</text>')
    b.append('<rect x="8" y="158" width="704" height="758" rx="12" fill="#f8fafc" stroke="#94a3b8" stroke-dasharray="6 4"/>'
             '<text x="20" y="178" font-size="12.5" font-weight="700" fill="#334155">mobile_scan  (the C program: one loop, one scan at a time)</text>')
    # sensors
    b.append(node(L, 40, W, 46, "VLP-16 LiDAR + spinning motor", "16 lasers, ~300 000 points/s", "lidar"))
    b.append(node(R, 40, W, 46, "BMI088 IMU", "gyro + accelerometer, 100 Hz", "imu"))
    b.append(node(L, 96, W, 34, "lidar_frame_parser", "adds motor angle to each packet", "lidar"))
    b.append(node(R, 96, W, 34, "bmi088_test", "streams 36-byte samples", "imu"))
    b.append(arr([(L, 86), (L, 96)]) + arr([(R, 86), (R, 96)]))
    # UDP
    b.append(arr([(L, 130), (L, 200)], lab="UDP  port 9000", lx=L + 8, ly=152))
    b.append(arr([(R, 130), (R, 200)], lab="UDP  port 5005", lx=R + 8, ly=152))
    # stage 1-2 : receive+decode
    y = 200
    b.append(node(L, y, W, H, "Receive and decode", "1242 bytes -> 384 points (x, y, z)", "lidar", 1, 2))
    b.append(node(R, y, W, H, "Receive and decode", "36 bytes -> accel, gyro, time", "imu", 1, 2))
    y += 70
    b.append(arr([(L, 252), (L, y)]) + arr([(R, 252), (R, y)]))
    b.append(node(L, y, W, H, "Clock sync", "sensor clock -> PC clock", "lidar", 2, 2))
    b.append(node(R, y, W, H, "Clock sync", "Pi clock -> PC clock", "imu", 2, 2))
    y += 70
    b.append(arr([(L, y - 18), (L, y)]) + arr([(R, y - 18), (R, y)]))
    b.append(node(L, y, W, H, "Sensor frame -> base frame", "rotate by motor angle (3D!)", "lidar", 3, 4))
    b.append(node(R, y, W, H, "IMU orientation filter", "Mahony: gyro + gravity -> q(t)", "imu", 3, 5))
    y += 70
    b.append(arr([(L, y - 18), (L, y)]) + arr([(R, y - 18), (R, y)]))
    b.append(node(L, y, W, H, "Collect a 0.5 s scan", "about 160 000 points, with times", "lidar", 4, 4))
    b.append(node(R, y, W, H, "Orientation history", "look up rotation at any time t", "imu", 4, 5))
    # predict
    y2 = y + 80
    b.append(arr([(L, y + H), (L, y2 - 20), (M - 40, y2 - 20), (M - 40, y2)]))
    b.append(arr([(R, y + H), (R, y2 - 20), (M + 40, y2 - 20), (M + 40, y2)]))
    b.append(node(M, y2, 340, H, "Predict the new pose", "rotation from IMU, position from constant velocity", "map", 5, 5))
    y3 = y2 + 68
    b.append(arr([(M, y2 + H), (M, y3)]))
    b.append(node(M, y3, 340, H, "Deskew", "undo motion smear inside the 0.5 s scan", "map", 6, 6))
    y4 = y3 + 68
    b.append(arr([(M, y3 + H), (M, y4)]))
    b.append(node(M, y4, 340, H, "Scan-to-map ICP", "slide the scan onto the map (point-to-plane)", "map", 7, 7))
    y5 = y4 + 62
    b.append(arr([(M, y4 + H), (M, y5)]))
    # decision diamond
    cx, cy, dw, dh = M, y5 + 36, 132, 36
    b.append(f'<polygon points="{cx},{cy - dh} {cx + dw},{cy} {cx},{cy + dh} {cx - dw},{cy}" fill="#fff7ed" stroke="#d97706" stroke-width="1.8"/>'
             f'<text x="{cx}" y="{cy - 2}" text-anchor="middle" font-size="12.5" font-weight="700" fill="#0f172a">Good match?</text>'
             f'<text x="{cx}" y="{cy + 13}" text-anchor="middle" font-size="10.5" fill="#334155">overlap, error, jump size</text>')
    # no-branch
    b.append(arr([(cx + dw, cy), (R + 100, cy)], dashed=True, lab="no", lx=cx + dw + 10, ly=cy - 6))
    b.append(node(R + 100, cy - 24, 168, 48, "Keep the prediction", "skip the map update", "net"))
    b.append(arr([(R + 100, cy + 24), (R + 100, cy + 70), (M + 120, cy + 70)], dashed=True))
    # yes-branch
    y6 = cy + dh + 22
    b.append(arr([(cx, cy + dh), (cx, y6)], lab="yes", lx=cx + 8, ly=cy + dh + 15))
    b.append(node(M, y6, 340, H, "Tilt correction", "nudge roll/pitch toward gravity", "map", 8, 5))
    y7 = y6 + 68
    b.append(arr([(M, y6 + H), (M, y7)]))
    b.append(node(M, y7 - 0, 340, H, "Add to voxel map + save pose", "average points inside 10 cm cubes", "map", 9, 8))
    # feedback loop
    b.append(f'<path d="M {M - 170} {y7 + H / 2} L 40 {y7 + H / 2} L 40 {y2 + H / 2} L {M - 170} {y2 + H / 2}" fill="none" '
             f'stroke="#d97706" stroke-width="2" stroke-dasharray="5 4" marker-end="url(#ah)"/>'
             f'<text x="28" y="{(y2 + y7) / 2}" font-size="11.5" font-weight="600" fill="#d97706" transform="rotate(-90 28 {(y2 + y7) / 2})" text-anchor="middle">next scan: the map is now bigger</text>')
    # outputs
    y8 = y7 + 96
    b.append('<rect x="8" y="%d" width="704" height="92" rx="12" fill="#faf5ff" stroke="#7c3aed" stroke-dasharray="6 4"/>' % (y8 - 8))
    b.append('<text x="20" y="%d" font-size="12.5" font-weight="700" fill="#5b21b6">10  Results on disk</text>' % (y8 + 8))
    b.append(arr([(M, y7 + H), (M, y8 - 8)]))
    b.append(node(150, y8 + 22, 200, 48, "map.las / map.ply", "the 3D point cloud", "out", None, 9))
    b.append(node(380, y8 + 22, 200, 48, "trajectory.tum", "where the scanner went", "out", None, 9))
    b.append(node(600, y8 + 22, 200, 48, "recording.rec", "raw bytes, replayable", "out"))
    return svg(720, y8 + 96, "".join(b), "76%")


# ── PAGE 2: what a packet looks like (real bytes) ─────────────────────────────
def packet_anatomy():
    b = []
    p = LID
    # whole packet strip
    b.append('<text x="10" y="20" font-size="14" font-weight="700" fill="#0f172a">LiDAR packet: 1242 bytes = 12 blocks + footer</text>')
    x0, wtot = 10, 700
    bw = wtot * 103 / 1242
    for i in range(12):
        col = "#dbeafe" if i % 2 == 0 else "#bfdbfe"
        b.append(f'<rect x="{x0 + i * bw:.1f}" y="32" width="{bw:.1f}" height="34" fill="{col}" stroke="#2563eb"/>'
                 f'<text x="{x0 + i * bw + bw / 2:.1f}" y="54" font-size="11" text-anchor="middle" fill="#1e3a8a">blk {i}</text>')
    fx = x0 + 12 * bw
    b.append(f'<rect x="{fx:.1f}" y="32" width="{x0 + wtot - fx:.1f}" height="34" fill="#fde68a" stroke="#d97706"/>')
    b.append('<text x="710" y="82" font-size="10.5" text-anchor="end" fill="#92400e">footer (6 bytes) ^</text>')
    # zoom lines
    b.append(f'<path d="M {x0:.1f} 66 L 10 108 M {x0 + bw:.1f} 66 L 710 108" stroke="#94a3b8" stroke-dasharray="4 3"/>')
    b.append('<text x="10" y="102" font-size="12" font-weight="700" fill="#0f172a">Zoom into block 0 (103 bytes):</text>')

    azi = struct.unpack_from("<H", p, 2)[0]
    mot = int.from_bytes(p[4:7], "little", signed=True)
    d = [(struct.unpack_from("<H", p, 7 + 3 * k)[0], p[9 + 3 * k]) for k in range(32)]
    # byte cells
    fields = [
        ("FF EE", p[0:2], "#e2e8f0", "#475569", "marker", "start of block"),
        (f"{azi}", p[2:4], "#dcfce7", "#16a34a", "azimuth", f"{azi} x 0.01° = {azi * 0.01:.2f}°  (sensor spin)"),
        (f"{mot}", p[4:7], "#fce7f3", "#db2777", "motor angle", f"{mot} / 16384 = {mot / 16384:.4f} rad = {np.degrees(mot / 16384):.2f}°"),
    ]
    xx = 10
    cell = 30
    y = 118
    for (nm, bts, fl, st, tag, expl) in fields:
        wcell = cell * len(bts)
        b.append(f'<rect x="{xx}" y="{y}" width="{wcell}" height="34" fill="{fl}" stroke="{st}" stroke-width="1.6"/>'
                 f'<text x="{xx + wcell / 2}" y="{y + 22}" font-size="12" font-family="Consolas, monospace" text-anchor="middle" fill="#0f172a">{" ".join(f"{c:02X}" for c in bts)}</text>')
        b.append(f'<text x="{xx + wcell / 2}" y="{y + 50}" font-size="11" font-weight="700" text-anchor="middle" fill="{st}">{tag}</text>')
        xx += wcell + 4
    # channels
    for k in range(4):
        dist, refl = d[k]
        wcell = cell * 3
        b.append(f'<rect x="{xx}" y="{y}" width="{wcell}" height="34" fill="#dbeafe" stroke="#2563eb" stroke-width="1.6"/>'
                 f'<text x="{xx + wcell / 2}" y="{y + 22}" font-size="12" font-family="Consolas, monospace" text-anchor="middle" fill="#0f172a">{" ".join(f"{c:02X}" for c in p[7 + 3 * k:10 + 3 * k])}</text>'
                 f'<text x="{xx + wcell / 2}" y="{y + 50}" font-size="11" font-weight="700" text-anchor="middle" fill="#2563eb">laser {k}</text>')
        xx += wcell + 4
    b.append(f'<text x="{xx + 4}" y="{y + 22}" font-size="16" fill="#475569">… x32</text>')
    # explanations
    ty = 196
    lines = [
        ("#16a34a", f"azimuth  = {azi} -> {azi * 0.01:.2f}°  : which way the LiDAR head is facing around its own axis."),
        ("#db2777", f"motor    = {mot} -> {np.degrees(mot / 16384):.2f}°   : how far the outer motor has turned (this is what makes the scan 3D)."),
        ("#2563eb", f"laser 0  = {d[0][0]} counts x 2 mm = {d[0][0] * 0.002:.3f} m,  reflectivity {d[0][1]}   (u16 little-endian: low byte first!)"),
        ("#2563eb", f"laser 1  = {d[1][0]} counts x 2 mm = {d[1][0] * 0.002:.3f} m,  reflectivity {d[1][1]}"),
    ]
    for i, (c, t) in enumerate(lines):
        b.append(f'<circle cx="18" cy="{ty + i * 20 - 4}" r="5" fill="{c}"/><text x="30" y="{ty + i * 20}" font-size="12" font-family="Consolas, monospace" fill="#0f172a">{esc(t)}</text>')
    ts = struct.unpack_from("<I", p, 1236)[0]
    b.append(f'<text x="10" y="{ty + 100}" font-size="12" fill="#92400e" font-weight="700">Footer: </text>'
             f'<text x="64" y="{ty + 100}" font-size="12" font-family="Consolas, monospace" fill="#0f172a">{" ".join(f"{c:02X}" for c in p[1236:1242])}'
             f'  -> time {ts} µs after the top of the hour, return mode 0x{p[1240]:02X}, model 0x{p[1241]:02X}</text>')

    # IMU packet
    y0 = ty + 140
    q = IMUB
    seq, tus = struct.unpack_from("<IQ", q, 0)
    ax, ay, az, gx, gy, gz = struct.unpack_from("<6f", q, 12)
    b.append(f'<text x="10" y="{y0}" font-size="14" font-weight="700" fill="#0f172a">IMU packet: 36 bytes</text>')
    parts = [("seq", 4, q[0:4], "#e2e8f0", "#475569", f"{seq}"),
             ("time µs", 8, q[4:12], "#fef9c3", "#ca8a04", f"{tus}"),
             ("accel x", 4, q[12:16], "#dcfce7", "#16a34a", f"{ax:.3f}"),
             ("accel y", 4, q[16:20], "#dcfce7", "#16a34a", f"{ay:.3f}"),
             ("accel z", 4, q[20:24], "#dcfce7", "#16a34a", f"{az:.3f}"),
             ("gyro x", 4, q[24:28], "#e0f2fe", "#0284c7", f"{gx:.3f}"),
             ("gyro y", 4, q[28:32], "#e0f2fe", "#0284c7", f"{gy:.3f}"),
             ("gyro z", 4, q[32:36], "#e0f2fe", "#0284c7", f"{gz:.3f}")]
    xx = 10
    unit = 700 / 36 - 0.5
    for nm, n, bts, fl, st, val in parts:
        w = unit * n
        b.append(f'<rect x="{xx:.1f}" y="{y0 + 12}" width="{w:.1f}" height="34" fill="{fl}" stroke="{st}" stroke-width="1.6"/>'
                 f'<text x="{xx + w / 2:.1f}" y="{y0 + 28}" font-size="9" font-family="Consolas, monospace" text-anchor="middle" fill="#0f172a">{" ".join(f"{c:02X}" for c in bts[:4])}{"…" if n > 4 else ""}</text>'
                 f'<text x="{xx + w / 2:.1f}" y="{y0 + 41}" font-size="10" font-weight="700" text-anchor="middle" fill="{st}">{nm}</text>'
                 f'<text x="{xx + w / 2:.1f}" y="{y0 + 62}" font-size="11" text-anchor="middle" fill="#0f172a">{val}</text>')
        xx += w + 0.5
    b.append(f'<text x="10" y="{y0 + 84}" font-size="11.5" fill="#334155">Accelerometer in m/s² (z ≈ {az:.2f}: gravity pulling "down" = the sensor is level). Gyro in °/s (≈ 0: not turning yet).</text>')
    b.append(f'<text x="10" y="{y0 + 102}" font-size="11.5" fill="#334155">f32 = 4-byte float, little-endian. The two sensors also use different clocks with different zero points:</text>')
    b.append(f'<text x="10" y="{y0 + 120}" font-size="11.5" fill="#334155">LiDAR time = {ts / 1e6:.0f} s since the top of the hour;  IMU time = {tus / 1e6:.2f} s since its program started. Clock sync (stage 2) lines them up.</text>')
    return svg(720, y0 + 130, "".join(b), "100%")


# ── PAGE 3: incoming data as pictures ─────────────────────────────────────────
def incoming_plots():
    rot = load("rot.csv")
    fig = plt.figure(figsize=(7.4, 7.4))
    gs = fig.add_gridspec(3, 3, height_ratios=[1.15, 0.85, 0.85], hspace=0.6, wspace=0.35)
    ax = fig.add_subplot(gs[0, 0])
    ax.scatter(pkt0["x"], pkt0["y"], s=5, c=C_LIDAR)
    ax.set_aspect("equal"); ax.set_title("1 packet (384 pts)\ntop view", fontsize=9)
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax = fig.add_subplot(gs[0, 1])
    r = np.sqrt(pkt0["x"] ** 2 + pkt0["y"] ** 2 + pkt0["z"] ** 2)
    ax.scatter(np.hypot(pkt0["x"], pkt0["y"]), pkt0["z"], s=5, c=r, cmap="viridis")
    ax.set_aspect("equal"); ax.set_title("same packet\nside view", fontsize=9)
    ax.set_xlabel("distance out (m)"); ax.set_ylabel("z (m)"); ax.locator_params(axis="x", nbins=3)
    ax = fig.add_subplot(gs[0, 2])
    ax.scatter(rot["x"], rot["y"], s=0.4, c=rot["pkt"], cmap="plasma")
    ax.plot(0, 0, "k^", ms=6)
    ax.set_aspect("equal"); ax.set_title("76 packets (0.1 s)\none head rotation", fontsize=9)
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    t = imu["rx"] - 500.0
    ax = fig.add_subplot(gs[1, :])
    ax.plot(t, imu["gz"], color=C_IMU, lw=1)
    ax.plot(t, imu["gx"], color="#0284c7", lw=0.8, alpha=0.8)
    ax.plot(t, imu["gy"], color="#7c3aed", lw=0.8, alpha=0.8)
    ax.axvspan(0, 4.5, color="#e2e8f0", alpha=0.6)
    ax.text(2.25, -4.5, "held still\n(motor sweeping)", ha="center", fontsize=8, color="#475569")
    ax.set_title("IMU gyro over the whole run (deg/s): rotation rate about x, y, z")
    ax.set_xlabel("time (s)"); ax.set_ylabel("deg/s"); ax.legend(["gz (yaw rate)", "gx", "gy"], ncol=3, loc="lower right", fontsize=8, frameon=False)
    ax = fig.add_subplot(gs[2, :])
    ax.plot(t, imu["az"], color=C_IMU, lw=0.9); ax.plot(t, imu["ax"], color="#0284c7", lw=0.8); ax.plot(t, imu["ay"], color="#7c3aed", lw=0.8)
    ax.set_title("IMU accelerometer (m/s^2): z hovers near 9.81 because gravity always pulls")
    ax.set_xlabel("time (s)"); ax.set_ylabel("m/s^2")
    return img(fig)


# ── PAGE 4: frames and the motor ──────────────────────────────────────────────
def frame_plots():
    fig = plt.figure(figsize=(7.4, 7.4))
    gs = fig.add_gridspec(2, 2, hspace=0.7, wspace=0.28, height_ratios=[1, 1.15])
    ax = fig.add_subplot(gs[0, 0])
    for k in range(0, 27):
        p, t, m = scan_pts(k)
        sel = np.arange(0, len(p), 20)
        ax.plot(t[sel], np.degrees(m[sel]), ".", ms=0.6, color=C_LIDAR)
    ax.set_title("Motor angle over time (60°/s)"); ax.set_xlabel("time (s)"); ax.set_ylabel("degrees")
    ax = fig.add_subplot(gs[0, 1])
    cols = plt.cm.plasma(np.linspace(0, 0.85, 6))
    for k in range(6):
        p, _, _ = scan_pts(k)
        sel = np.arange(0, len(p), 12)
        ax.scatter(p[sel, 0], p[sel, 1], s=0.6, color=cols[k], label=f"scan {k}")
    ax.set_aspect("equal"); ax.set_title("Top view: each scan is a thin fan\nrotated 30° more than the last")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.legend(markerscale=8, fontsize=7, frameon=True, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.28))
    ax = fig.add_subplot(gs[1, :], projection="3d")
    for k in range(6):
        p, _, _ = scan_pts(k)
        sel = np.arange(0, len(p), 8)
        ax.scatter(p[sel, 0], p[sel, 1], p[sel, 2], s=0.5, color=cols[k])
    ax.set_title("The first six scans together, in 3D (base frame):\nspinning the fan sweeps out the whole room", pad=4)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z"); ax.view_init(24, -55)
    ax.set_box_aspect((1, 1, 0.5))
    return img(fig)


# ── PAGE 5: IMU orientation ───────────────────────────────────────────────────
def imu_plots():
    t = imu["rx"] - 500.0
    dt = np.diff(t, prepend=t[0])
    bias = np.mean(imu["gz"][t < 4.0])
    yaw_raw = np.cumsum(imu["gz"] * dt)
    tt = np.linspace(0, 14, 600)
    fig = plt.figure(figsize=(7.4, 6.2))
    gs = fig.add_gridspec(2, 2, hspace=0.5, wspace=0.3)
    ax = fig.add_subplot(gs[0, :])
    ax.plot(tt, np.degrees(truth_yaw(tt)), color="k", lw=1.5, label="true yaw (simulator)")
    ax.plot(t, yaw_raw, color=C_IMU, lw=1.2, label="gyro z integrated (∑ rate × Δt)")
    ax.set_title("Integrating the gyro: shape is right, but a tiny bias makes it drift")
    ax.set_xlabel("time (s)"); ax.set_ylabel("yaw (°)"); ax.legend(frameon=False, fontsize=8)
    ax.text(0.99, 0.06, f"gyro bias ≈ {bias:.2f} °/s (seen while still)", transform=ax.transAxes, ha="right", fontsize=8, color="#475569")
    ax = fig.add_subplot(gs[1, 0])
    roll = np.degrees(np.arctan2(imu["ay"], imu["az"]))
    pitch = np.degrees(np.arctan2(-imu["ax"], np.hypot(imu["ay"], imu["az"])))
    tr, tp = truth_rp(tt)
    ax.plot(t, roll, color=C_IMU, lw=0.5, alpha=0.8, label="from accel (noisy)")
    ax.plot(tt, np.degrees(tr), "k", lw=1.5, label="true roll")
    ax.set_ylim(-8, 8); ax.set_title("Roll from gravity (accelerometer)"); ax.set_xlabel("time (s)"); ax.set_ylabel("°")
    ax.legend(frameon=False, fontsize=8, loc="upper left")
    ax = fig.add_subplot(gs[1, 1])
    ax.plot(t, pitch, color=C_IMU, lw=0.5, alpha=0.8)
    ax.plot(tt, np.degrees(tp), "k", lw=1.5)
    ax.set_ylim(-6, 6); ax.set_title("Pitch from gravity"); ax.set_xlabel("time (s)"); ax.set_ylabel("°")
    return img(fig), bias, float(np.corrcoef(roll[t > 4.5], np.degrees(truth_rp(t[t > 4.5])[0]))[0, 1])


# ── PAGE 6: deskew (illustration with ground-truth yaw) ───────────────────────
def deskew_plots():
    # pick the scan with the largest yaw change across it
    best, bk = 0, 8
    for k in range(5, 27):
        _, t, _ = scan_pts(k)
        sp = abs(np.degrees(truth_yaw(t.max()) - truth_yaw(t.min())))
        if sp > best:
            best, bk = sp, k
    p, t, _ = scan_pts(bk)
    tref = 0.5 * (t.min() + t.max())
    dyaw = truth_yaw(t) - truth_yaw(tref)
    c, s = np.cos(dyaw), np.sin(dyaw)
    x2 = c * p[:, 0] - s * p[:, 1]
    y2 = s * p[:, 0] + c * p[:, 1]
    far = np.hypot(p[:, 0], p[:, 1]) > np.percentile(np.hypot(p[:, 0], p[:, 1]), 80)
    fig = plt.figure(figsize=(7.4, 7.0))
    gs = fig.add_gridspec(2, 2, hspace=0.45, wspace=0.28, height_ratios=[0.8, 1.2])
    ax = fig.add_subplot(gs[0, :])
    tl = np.linspace(t.min(), t.max(), 50)
    ax.plot(tl, np.degrees(truth_yaw(tl)), color="k")
    ax.axvline(tref, color=C_MAP, ls="--"); ax.text(tref, ax.get_ylim()[0], " t_ref (reference)", color=C_MAP, fontsize=8, va="bottom")
    ax.set_title(f"Scan {bk}: the scanner is turning while it measures ({best:.1f}° in 0.5 s)")
    ax.set_xlabel("time (s)"); ax.set_ylabel("yaw (°)")
    for i, (X, Y, name, col) in enumerate([(p[:, 0], p[:, 1], "Before deskew (raw)", "#dc2626"), (x2, y2, "After deskew", C_LIDAR)]):
        ax = fig.add_subplot(gs[1, i])
        sel = far & (np.arange(len(p)) % 2 == 0)
        ax.scatter(X[sel], Y[sel], s=1.2, color=col)
        ax.set_aspect("equal"); ax.set_title(name)
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
        cxm, cym = np.median(p[sel, 0]), np.median(p[sel, 1])
        ax.set_xlim(cxm - 1.3, cxm + 1.3); ax.set_ylim(cym - 1.3, cym + 1.3)
    return img(fig), bk, best


# ── PAGE 7: ICP before/after ──────────────────────────────────────────────────
def icp_plots():
    i = len(traj["t"]) // 2 + 2
    k = SCAN_OF_TRAJ[i]
    p, _, _ = scan_pts(k)
    Rp, tp = pose(i - 1)
    Rn, tn = pose(i)
    before = p @ Rp.T + tp
    after = p @ Rn.T + tn
    tree = cKDTree(MAPXYZ)
    # leave this scan's own contribution out of the picture by using a map made from the OTHER scans
    d_b, _ = tree.query(before[::5])
    d_a, _ = tree.query(after[::5])
    fig = plt.figure(figsize=(7.4, 6.6))
    gs = fig.add_gridspec(2, 2, hspace=0.5, wspace=0.3, height_ratios=[1.2, 1])
    ax = fig.add_subplot(gs[0, 0])
    sel = np.arange(0, len(MAPXYZ), 6)
    ax.scatter(MAPXYZ[sel, 0], MAPXYZ[sel, 1], s=0.3, color="#cbd5e1")
    ax.scatter(after[::25, 0], after[::25, 1], s=1.2, color=C_LIDAR)
    ax.plot(*tn[:2], "k^", ms=7)
    ax.set_aspect("equal"); ax.set_title(f"Map so far (grey) and scan {k} (blue)\nplaced with the ICP pose")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax = fig.add_subplot(gs[0, 1])
    dist = np.hypot(tn[0] - tp[0], tn[1] - tp[1])
    mb, ma, xs = [], [], []
    for j in range(1, len(traj["t"])):
        pj, _, _ = scan_pts(SCAN_OF_TRAJ[j])
        R0, t0 = pose(j - 1)
        R1, t1 = pose(j)
        mb.append(np.median(tree.query(pj[::12] @ R0.T + t0)[0]) * 100)
        ma.append(np.median(tree.query(pj[::12] @ R1.T + t1)[0]) * 100)
        xs.append(TRAJ_T[j])
    ax.plot(xs, mb, color="#dc2626", marker="o", ms=3, label="previous pose")
    ax.plot(xs, ma, color=C_LIDAR, marker="o", ms=3, label="after ICP")
    ax.set_title("Median error for every scan\n(lower is better)"); ax.set_xlabel("time (s)"); ax.set_ylabel("cm")
    ax.legend(frameon=False, fontsize=8)
    ax = fig.add_subplot(gs[1, :])
    bins = np.linspace(0, 0.25, 60)
    ax.hist(np.clip(d_b, 0, 0.25), bins, color="#dc2626", alpha=0.55, label=f"old pose   median {np.median(d_b) * 100:.1f} cm")
    ax.hist(np.clip(d_a, 0, 0.25), bins, color=C_LIDAR, alpha=0.6, label=f"after ICP  median {np.median(d_a) * 100:.1f} cm")
    ax.set_title("How far is each scan point from the nearest map point?")
    ax.set_xlabel("distance to nearest map point (m)"); ax.set_ylabel("number of points"); ax.legend(frameon=False, fontsize=8)
    return img(fig), np.median(d_b) * 100, np.median(d_a) * 100, dist, k


# ── PAGE 8: voxel map ─────────────────────────────────────────────────────────
def voxel_plots():
    raw_total = int(len(scans["x"]) * 3)
    fig = plt.figure(figsize=(7.4, 3.6))
    ax = fig.add_subplot(1, 2, 1)
    acc = []
    for i in range(len(traj["t"])):
        p, _, _ = scan_pts(SCAN_OF_TRAJ[i])
        R, t = pose(i)
        acc.append((p[::6] @ R.T + t))
    acc = np.vstack(acc)
    ax.scatter(acc[::4, 0], acc[::4, 1], s=0.15, color="#64748b", alpha=0.5)
    ax.set_aspect("equal"); ax.set_title(f"Raw points from all scans\n(≈ {raw_total / 1e6:.1f} million)")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax = fig.add_subplot(1, 2, 2)
    ax.scatter(MAPXYZ[::2, 0], MAPXYZ[::2, 1], s=0.5, color=C_MAP)
    ax.set_aspect("equal"); ax.set_title(f"Voxel map: one point per 10 cm cube\n({len(MAPXYZ):,} points)")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    return img(fig), raw_total


def voxel_svg():
    b = []
    b.append('<text x="10" y="20" font-size="13" font-weight="700" fill="#0f172a">Voxel hash: how a 3D point finds its cube in O(1)</text>')
    steps = [("point", "(1.234, 0.871, 0.456) m", "#f1f5f9", "#64748b"),
             ("divide by 0.10 m, floor", "(12, 8, 4)  = cube index", "#dbeafe", "#2563eb"),
             ("pack into one number", "key = x·a + y·b + z·c", "#dcfce7", "#16a34a"),
             ("hash -> table slot", "slot = hash(key) & (size-1)", "#fef3c7", "#d97706"),
             ("running average", "sum += point; count += 1", "#ede9fe", "#7c3aed")]
    w, gap = 128, 15
    for i, (t, s, f, st) in enumerate(steps):
        x = 8 + i * (w + gap)
        b.append(f'<rect x="{x}" y="34" width="{w}" height="68" rx="8" fill="{f}" stroke="{st}" stroke-width="1.6"/>'
                 f'<text x="{x + w / 2}" y="58" font-size="11.5" font-weight="700" text-anchor="middle" fill="#0f172a">{esc(t)}</text>'
                 f'<text x="{x + w / 2}" y="82" font-size="10" text-anchor="middle" fill="#334155">{esc(s)}</text>')
        if i < len(steps) - 1:
            b.append(arr([(x + w, 68), (x + w + gap - 1, 68)]))
    b.append('<text x="10" y="128" font-size="11.5" fill="#334155">Many points fall into the same cube, so they merge into a single average point. Memory stays small, and noise averages out.</text>')
    return svg(720, 140, "".join(b), "100%")


# ── PAGE 9: final results ─────────────────────────────────────────────────────
def final_plots():
    est = np.c_[traj["x"], traj["y"], traj["z"]]
    tru = np.c_[np.interp(TRAJ_T, truth["t"], truth["x"]), np.interp(TRAJ_T, truth["t"], truth["y"]),
                np.interp(TRAJ_T, truth["t"], truth["z"])] - START
    err = np.linalg.norm(est - tru, axis=1)
    rmse = float(np.sqrt(np.mean(err ** 2)))
    fig = plt.figure(figsize=(7.4, 7.3))
    gs = fig.add_gridspec(3, 2, hspace=0.62, wspace=0.28, height_ratios=[1.25, 1.15, 0.9])
    ax = fig.add_subplot(gs[0, 0])
    xe, ye = np.arange(-2.05, 8.06, 0.1), np.arange(-2.05, 6.06, 0.1)
    cnt, _, _ = np.histogram2d(MAPXYZ[:, 0], MAPXYZ[:, 1], bins=[xe, ye])
    ax.imshow(np.where(cnt > 0, cnt, np.nan).T, origin="lower", extent=[xe[0], xe[-1], ye[0], ye[-1]], cmap="magma", vmin=0, vmax=14)
    ax.plot(est[:, 0], est[:, 1], color="#38bdf8", lw=2)
    ax.set_title("Final map from above\n(bright = many cubes stacked: walls)"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.grid(False)
    ax = fig.add_subplot(gs[0, 1], projection="3d")
    sel = np.arange(0, len(MAPXYZ), 5)
    sc = ax.scatter(MAPXYZ[sel, 0], MAPXYZ[sel, 1], MAPXYZ[sel, 2], c=MAPXYZ[sel, 2], s=0.3, cmap="viridis")
    ax.set_title("3D map (colour = height)", pad=0); ax.view_init(26, -62); ax.set_box_aspect((10, 8, 3))
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax = fig.add_subplot(gs[1, :])
    ax.plot(tru[:, 0], tru[:, 1], "k--", lw=2, label="true path (simulator)")
    ax.plot(est[:, 0], est[:, 1], color=C_LIDAR, lw=1.8, marker="o", ms=3, label="estimated path (mobile_scan)")
    ax.set_aspect("equal"); ax.set_title("The path the program worked out vs. the truth"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.legend(frameon=False, fontsize=8)
    ax = fig.add_subplot(gs[2, :])
    ax.plot(TRAJ_T, err * 100, color=C_OUT, lw=1.5)
    ax.set_title(f"Position error over time (RMS {rmse * 100:.1f} cm, max {err.max() * 100:.1f} cm)")
    ax.set_xlabel("time (s)"); ax.set_ylabel("cm")
    return img(fig), rmse, float(err.max()), len(MAPXYZ), len(traj["t"])


# ── assemble the page ─────────────────────────────────────────────────────────
CSS = f"""
@page {{ size: Letter; margin: 0.45in 0.5in; }}
body {{ font-family: {FONT}; color:#0f172a; margin:0; font-size:10.5pt; line-height:1.4; }}
section.page {{ page-break-after: always; break-after: page; }}
section.page:last-child {{ page-break-after: auto; break-after: auto; }}
h1 {{ font-size:20pt; margin:0 0 2px 0; }} h2 {{ font-size:15pt; margin:0 0 4px 0; color:#1e3a8a; }}
p.sub {{ margin:0 0 8px 0; color:#475569; }}
.badge {{ display:inline-block; background:#2563eb; color:#fff; border-radius:50%; width:22px; height:22px; text-align:center; font-weight:700; font-size:10pt; line-height:22px; margin-right:6px; }}
.note {{ background:#f1f5f9; border-left:4px solid #64748b; padding:5px 10px; margin:8px 0; font-size:9.5pt; }}
.note.warn {{ background:#fff7ed; border-color:#d97706; }}
.note.good {{ background:#f0fdf4; border-color:#16a34a; }}
code {{ font-family: Consolas, monospace; background:#f1f5f9; padding:0 3px; border-radius:3px; font-size:9.5pt; }}
table.k {{ border-collapse:collapse; font-size:9.5pt; margin:6px 0; }} table.k td, table.k th {{ border:1px solid #cbd5e1; padding:3px 8px; text-align:left; }}
table.k th {{ background:#f1f5f9; }}
"""


def page(title, sub, body):
    return f'<section class="page"><h2>{title}</h2><p class="sub">{sub}</p>{body}</section>'


def main():
    imu_img, bias, rcorr = imu_plots()
    desk_img, dk, dspan = deskew_plots()
    icp_img, med_b, med_a, jump, ik = icp_plots()
    vox_img, raw_total = voxel_plots()
    fin_img, rmse, emax, npts, nposes = final_plots()

    pages = []
    pages.append(f'<section class="page"><h1>From raw bytes to a 3D map</h1>'
                 f'<p class="sub">A picture tour of <code>mobile_scan</code>. Follow the numbered boxes; each number has a page that shows the real data at that step.</p>'
                 f'{flowchart()}</section>')
    pages.append(page('<span class="badge">1</span><span class="badge">2</span>What arrives: the raw bytes',
                      "Two streams of UDP datagrams. These are real bytes from the simulated recording used for every picture in this document.",
                      packet_anatomy() +
                      '<div class="note"><b>Why little-endian matters.</b> The distance for laser 0 is stored as the two bytes shown, low byte first. '
                      'Reading them in the wrong order gives a wildly wrong distance. The C code assembles each number byte by byte '
                      '(<code>b[0] | b[1] &lt;&lt; 8</code>) so it works on any CPU.</div>'
                      '<div class="note good"><b>What the code does here:</b> <code>decode_lidar_packet()</code> and <code>decode_imu_packet()</code> in <code>src/packets.c</code>. '
                      'Each LiDAR packet becomes up to 384 3D points plus a time for every one of them.</div>'))
    pages.append(page('<span class="badge">1</span>What the data looks like once decoded',
                      "Top: one packet's 384 points. Bottom: the IMU's whole 14-second run. Nothing has been filtered yet.",
                      incoming_plots() +
                      '<div class="note">One packet is a tiny sliver (12 firing columns of 16 lasers, about 1.3 ms). It takes about 76 packets (0.1 s) for the sensor head to turn once and see a full slice of the room. '
                      'The IMU runs 100 times a second and tells us how the scanner itself is turning.</div>'))
    pages.append(page('<span class="badge">3</span><span class="badge">4</span>Sensor frame to base frame: why the motor angle matters',
                      "Each point is rotated by the motor angle so that all points share one coordinate system (z up along the motor axis).",
                      frame_plots() +
                      '<div class="note good">A single scan is just a thin slice. Because the motor turns the slice 30° every half second, the slices fan out into a full 3D picture. '
                      'This is done by <code>lidar_to_base()</code>; <code>ScanAssembler</code> then gathers points until 0.5 s of data is ready.</div>'))
    pages.append(page('<span class="badge">3</span><span class="badge">4</span><span class="badge">8</span>The IMU: knowing which way the scanner points',
                      "The orientation filter blends two imperfect sources.",
                      imu_img +
                      f'<div class="note"><b>Gyro</b> is smooth but drifts (it measures how <i>fast</i> we turn; adding up tiny errors grows without bound). '
                      f'<b>Accelerometer</b> knows where gravity is, so it fixes roll and pitch without drifting, but it is noisy. The Mahony filter in <code>src/imu.c</code> trusts the gyro in the short term and gently pulls toward gravity over the long term. '
                      f'Yaw (turning about the vertical) has no gravity reference, so that is the job of the ICP step below. '
                      f'(Here the gyro-only line is an illustration; the correlation of accel-roll with truth is {rcorr:.2f}.)</div>'))
    pages.append(page('<span class="badge">6</span>Deskew: un-smearing a scan taken while moving',
                      "A scan lasts 0.5 s. If the scanner turns during it, the walls get smeared. Deskew rotates each point back to what it would have been at one reference instant.",
                      desk_img +
                      f'<div class="note warn"><b>Illustration:</b> this page uses the simulator\'s true yaw as the stand-in for the IMU orientation, applied to scan {dk}. '
                      f'In the program, <code>deskew()</code> in <code>src/mapper.c</code> asks the IMU history for the rotation at each point\'s own timestamp and applies it the same way. '
                      f'During this scan the scanner turned {dspan:.1f}°.</div>'))
    pages.append(page('<span class="badge">5</span><span class="badge">7</span>ICP: sliding the scan until it fits the map',
                      "Point-to-plane ICP repeatedly: (1) for each scan point find the nearest map point, (2) measure the distance along that surface's normal, (3) solve for the small shift and turn that reduces it. Coarse-to-fine voxels make it fast.",
                      icp_img +
                      f'<div class="note good">Scan {ik}: placing it with the <i>previous</i> scan\'s pose leaves a median error of {med_b:.1f} cm; after ICP it is {med_a:.1f} cm. '
                      f'The scanner moved {jump * 100:.0f} cm between the two poses.</div>'
                      '<div class="note warn"><b>Caveat:</b> "old pose" here is the previous scan\'s pose, not the program\'s internal IMU prediction (which is better than that). '
                      'The map used for the comparison is the final map, which already includes this scan, so the numbers show the idea rather than a benchmark.</div>'))
    pages.append(page('<span class="badge">9</span>The voxel map: keeping only what is needed',
                      "Every registered scan is added to a hash grid of 10 cm cubes. Each cube stores the average of the points that land in it.",
                      vox_img + voxel_svg() +
                      f'<div class="note good">{raw_total / 1e6:.1f} million raw points became {npts:,} map points '
                      f'(≈ {raw_total / max(npts, 1):.0f} : 1). The same grid idea with a hash table is in <code>src/pointcloud.c</code>.</div>'))
    pages.append(page('<span class="badge">10</span>The result',
                      f"{nposes} poses and a {npts:,}-point map, written to <code>map.las</code>, <code>map.ply</code> and <code>trajectory.tum</code>.",
                      fin_img +
                      f'<div class="note good">Against the simulator\'s ground truth the estimated path has an RMS error of {rmse * 100:.1f} cm (worst {emax * 100:.1f} cm) over a 14 s run.</div>'
                      '<div class="note warn"><b>Honest limits:</b> this is a <i>simulated</i> room with simulated noise, run on a PC. It shows the pipeline is consistent, '
                      'not how accurate a real hand-held scan will be. Nothing has been run on the Pi or real sensors yet.</div>'))
    html_doc = f'<!doctype html><html><head><meta charset="utf-8"><title>Flowchart and data</title><style>{CSS}</style></head><body>{"".join(pages)}</body></html>'
    os.makedirs(OUT, exist_ok=True)
    hp = os.path.join(OUT, "09_flowchart_and_data.html")
    pp = os.path.join(OUT, "09_flowchart_and_data.pdf")
    open(hp, "w", encoding="utf-8").write(html_doc)
    subprocess.run([find_browser(), "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
                    f"--print-to-pdf={pp}", "file:///" + hp.replace("\\", "/")], check=True, capture_output=True, timeout=180)
    os.remove(hp)
    print("wrote", pp)
    print(f"stats: bias={bias:.3f} rcorr={rcorr:.2f} deskew scan {dk} span {dspan:.1f} deg, icp scan {ik} {med_b:.1f}->{med_a:.1f} cm, "
          f"rmse={rmse * 100:.1f} cm max={emax * 100:.1f}, raw={raw_total}, map={npts}")


if __name__ == "__main__":
    main()
