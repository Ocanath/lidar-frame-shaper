#!/usr/bin/env python3
"""
Build  docs/pdf/13_embedded_c_lesson.pdf  from  docs/lesson/lesson.md.in .

    python docs/lesson/run_examples.py     # first: compile + run every program, saves lesson/out/*.txt
    python docs/lesson/build_lesson.py     # then: build the PDF

Every function name, line number, code excerpt and program output in the PDF is looked up in the
real source or taken from a real run, never typed by hand:

    {{loc:file:regex}}             `file:LINE` of the first line matching the regex
    {{func:file:name}}             the whole function `name` as a code block
    {{lines:file:regex:count}}     `count` lines starting at the first line matching the regex
    {{src:name}} / {{out:name}}    an example's source / what it printed when it was run
    {{v:key}}                      a number computed in this script (see values())
    @@FIG:name@@                   a vector diagram (see FIGS)

`file` is relative to src/, or starts with examples/ , homework/ , solutions/ (relative to lesson/).
Needs: pip install markdown, and Microsoft Edge or Chrome (printed headless).
"""
import html
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.dirname(HERE)
ROOT = os.path.dirname(DOCS)
SRC = os.path.join(ROOT, "src")
sys.path.insert(0, DOCS)
import build_pdfs as B  # noqa: E402  (reuses the project's diagram helpers and page style)

box, group, arrow, label, svg = B.box, B.group, B.arrow, B.label, B.svg


# ── numbers used in the text (computed, so they cannot drift from the code) ─────────────────────
def values():
    seq_us, laser_us = 55.296, 2.304
    pkt_us = 12 * 2 * seq_us
    pps = 1e6 / pkt_us
    v = {
        "pkt_us": f"{pkt_us:,.1f}",
        "pps": f"{pps:,.1f}",
        "pts_max": f"{pps * 384:,.0f}",
        "bps": f"{pps * 1242:,.0f}",
        "kbps": f"{pps * 1242 / 1000:,.0f}",
        "q_s": f"{8192 / pps:.2f}",
        "q_bytes": f"{8192 * 2072:,}",
        "q_mib": f"{8192 * 2072 / 2**20:.1f}",
        "q_small_bytes": f"{8192 * 1272:,}",
        "q_saved_mib": f"{8192 * (2072 - 1272) / 2**20:.1f}",
        "stall_lost_s": f"{12 - 8192 / pps:.2f}",
        "stall_lost_pkts": f"{(12 - 8192 / pps) * pps:,.0f}",
        "disk_hours": f"{(27000 - 300) / 1.0 / 3600:.1f}",
        "disk_secs": f"{(27000 - 300) / 1.0:,.0f}",
        "ram160": f"{2**30 / 160 / 1e6:.1f}",
        "ram80": f"{2**30 / 80 / 1e6:.1f}",
        "q14_res_deg": f"{(1 / 16384) * 180 / 3.141592653589793:.4f}",
        "q14_range": f"{2**23 / 16384:.0f}",
    }
    # HW1: decode the hex dump by an independent Python implementation and check the template's claims
    blk = bytes([0xFF, 0xEE, 0x10, 0x27, 0x00, 0x80, 0xFF, 0xE8, 0x03, 0x00, 0xD0, 0x07, 0x80, 0x00, 0x00, 0xFF])
    az = (blk[2] | blk[3] << 8) * 0.01
    raw = blk[4] | blk[5] << 8 | blk[6] << 16
    raw = raw - (1 << 24) if raw & 0x800000 else raw
    d = [(blk[7 + 3 * i] | blk[8 + 3 * i] << 8) * 0.002 for i in range(3)]
    v.update({"hw1_az": f"{az:.2f}", "hw1_raw": str(raw), "hw1_motor": f"{raw / 16384:.4f}",
              "hw1_d0": f"{d[0]:.3f}", "hw1_d1": f"{d[1]:.3f}", "hw1_d2": f"{d[2]:.3f}",
              "hw1_az_raw": str(blk[2] | blk[3] << 8), "hw1_raw_hex": "0xFF8000"})
    assert (v["hw1_az"], v["hw1_motor"], v["hw1_d0"], v["hw1_d1"], v["hw1_d2"]) == (
        "100.00", "-2.0000", "2.000", "4.000", "0.000"), "HW1 numbers changed: update the template text"
    return v


# ── looking things up in the real source ────────────────────────────────────────────────────────
def path_of(spec):
    if spec.split("/")[0] in ("examples", "homework", "solutions"):
        return os.path.join(HERE, spec)
    return os.path.join(SRC, spec)


def read(spec):
    with open(path_of(spec), encoding="utf-8") as f:
        return f.read().split("\n")


def find(spec, regex, start=0):
    rx = re.compile(regex)
    for i, ln in enumerate(read(spec)[start:], start):
        if rx.search(ln):
            return i
    raise SystemExit(f"lookup failed: {regex!r} not found in {spec}")


def fence(code, header=None):
    body = "\n".join(([f"/* {header} */"] if header else []) + code)
    return "\n```c\n" + body + "\n```\n"


def p_loc(spec, regex):
    return f"`{os.path.basename(spec)}:{find(spec, regex) + 1}`"


def p_func(spec, name):
    i = find(spec, r"^[A-Za-z_][\w \t\*]*\b" + re.escape(name) + r"\s*\(")
    lines = read(spec)
    j = i
    while lines[j] != "}":
        j += 1
    return fence(lines[i:j + 1], f"{os.path.basename(spec)}:{i + 1}")


def p_lines(spec, regex, count):
    i = find(spec, regex)
    return fence(read(spec)[i:i + int(count)], f"{os.path.basename(spec)}:{i + 1}")


def example_path(name):
    for d in ("examples", "solutions", "homework"):
        if os.path.exists(os.path.join(HERE, d, name + ".c")):
            return f"{d}/{name}.c"
    raise SystemExit(f"no program named {name}")


def p_src(name):
    return fence(read(example_path(name)))


def p_out(name):
    with open(os.path.join(HERE, "out", name + ".txt"), encoding="utf-8") as f:
        text = f.read().rstrip("\n")
    return "\n```text\n" + text + "\n```\n"


# ── diagrams ────────────────────────────────────────────────────────────────────────────────────
def note(x, y, lines, color="#475569"):
    return "".join(label(x, y + 14 * i, t, "start", 11.5, color, "400") for i, t in enumerate(lines))


def arch_diagram():
    b = [group(190, 70, 526, 514, "mobile_scan: one program, four threads")]
    # other programs on the Pi (outside the process)
    b.append(box(206, 8, 110, 44, ["lidar_frame_parser", "UDP 127.0.0.1:9000"], "net", size=12))
    b.append(box(326, 8, 110, 44, ["bmi088_test", "UDP 127.0.0.1:5005"], "net", size=12))
    b.append(arrow([(261, 52), (261, 106)]))
    b.append(arrow([(381, 52), (381, 106)]))
    # listener threads -> queue
    b.append(box(206, 106, 110, 56, ["thread: LiDAR", "listener_main"], "lidar", size=12))
    b.append(box(326, 106, 110, 56, ["thread: IMU", "listener_main"], "lidar", size=12))
    b.append(arrow([(261, 162), (261, 196)]))
    b.append(arrow([(381, 162), (381, 196)]))
    b.append(box(206, 196, 230, 60, ["RxQueue (ring buffer)", "rxq_push / rxq_pop, mutex + condvar"], "map", size=13))
    b.append(arrow([(321, 256), (321, 286)]))
    b.append(box(206, 286, 230, 60, ["main thread: device_run loop", "pop, record, feed, publish"], "imu", size=13))
    b.append(arrow([(321, 346), (321, 376)]))
    b.append(box(206, 376, 230, 60, ["pipeline_feed", "decode, clock sync, scan, ICP map"], "imu", size=13))
    b.append(arrow([(321, 436), (321, 466)]))
    b.append(box(206, 466, 230, 50, ["files on disk", "map.laz  raw.rec  session.log"], "out", size=13))
    # panel thread
    b.append(box(470, 286, 230, 60, ["thread: panel_main", "polls every 10 ms"], "lidar", size=13))
    b.append(arrow([(436, 306), (470, 306)]))
    b.append(arrow([(470, 326), (436, 326)]))
    b.append(label(453, 280, "atomics", "middle", 11, "#64748b", "600"))
    b.append(arrow([(585, 346), (585, 376)]))
    b.append(box(470, 376, 230, 56, ["PanelIo", "struct of function pointers"], "map", size=13))
    b.append(arrow([(524, 432), (524, 462)]))
    b.append(arrow([(646, 432), (646, 462)]))
    b.append(box(470, 462, 108, 52, ["gpio.c", "the real pins"], "out", size=12))
    b.append(box(592, 462, 108, 52, ["sim_io_open", "fake, for the PC"], "net", size=12))
    b.append(arrow([(524, 514), (524, 600)]))
    b.append(box(470, 600, 108, 40, ["buttons + LEDs"], "out", size=12, bold_first=False))
    # margin notes
    b.append(note(14, 112, ["Producers only stamp the", "arrival time, push, and", "loop. They never wait", "for the main thread."]))
    b.append(note(14, 202, ["Bounded: when it is full", "the NEW datagram is", "dropped and counted."]))
    b.append(note(14, 292, ["The main thread owns the", "map: no lock needed", "around the SLAM data."]))
    b.append(note(14, 382, ["Same code for live and", "replay (--replay)."]))
    b.append(note(14, 472, ["Atomic writes every few", "seconds; raw.rec is", "flushed every second."]))
    # legend
    legend = [("lidar", "a thread"), ("map", "shared data / abstraction"), ("imu", "main-loop work"),
              ("out", "hardware or disk"), ("net", "another program / a fake")]
    for i, (k, t) in enumerate(legend):
        y = 548 + i * 18
        fill, stroke = B.PALETTE[k]
        b.append(f'<rect x="14" y="{y - 10}" width="14" height="12" rx="3" fill="{fill}" stroke="{stroke}" stroke-width="1.3"/>')
        b.append(label(36, y, t, "start", 11.5, "#334155", "400"))
    return svg(720, 650, "".join(b))


def ring_diagram():
    b = [label(20, 20, "A ring buffer with capacity 6 holding 4 items (head = 4, count = 4)", size=14, weight="700", color="#0f172a")]
    x0, w, y, h = 60, 94, 118, 46
    filled = {4: "d1", 5: "d2", 0: "d3", 1: "d4"}
    for i in range(6):
        x = x0 + i * 100
        fill, stroke = B.PALETTE["map"] if i in filled else ("#ffffff", "#94a3b8")
        b.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
        b.append(label(x + w / 2, y + 28, filled.get(i, "empty"), "middle", 15 if i in filled else 12,
                       "#0f172a" if i in filled else "#94a3b8", "600" if i in filled else "400"))
        b.append(label(x + w / 2, y + h + 18, f"slot {i}", "middle", 12, "#64748b", "400"))
    b.append(arrow([(x0 + 4 * 100 + w / 2, y - 6), (x0 + 4 * 100 + w / 2, y - 26)], color="#16a34a"))
    b.append(label(x0 + 4 * 100 + w / 2, y - 32, "head: next to pop (oldest)", "middle", 12, "#166534"))
    b.append(arrow([(x0 + 2 * 100 + w / 2, y + h + 56), (x0 + 2 * 100 + w / 2, y + h + 26)], color="#2563eb"))
    b.append(label(x0 + 2 * 100 + w / 2, y + h + 74, "next push lands in slot (head + count) % cap = (4 + 4) % 6 = 2", "middle", 12, "#1d4ed8"))
    b.append(f'<path d="M {x0 + 5 * 100 + w / 2} {y - 4} L {x0 + 5 * 100 + w / 2} {y - 54} L {x0 + w / 2} {y - 54} L {x0 + w / 2} {y - 6}" '
             f'fill="none" stroke="#d97706" stroke-width="1.6" stroke-dasharray="5 4" marker-end="url(#ah)"/>')
    b.append(label(x0 + 2.5 * 100, y - 60, "wraps around: after slot 5 comes slot 0 (that is what % cap does)", "middle", 12, "#92400e"))
    return svg(720, 264, "".join(b))


def race_diagram():
    b = [label(20, 20, "Two threads do  counter++  (which is really: read, add, write)", size=14, weight="700", color="#0f172a")]
    b.append(label(130, 52, "thread A", "middle", 13, "#1d4ed8", "700"))
    b.append(label(360, 52, "shared counter", "middle", 13, "#92400e", "700"))
    b.append(label(590, 52, "thread B", "middle", 13, "#166534", "700"))
    rows = [
        (66, None, "counter = 5", None, False),
        (112, "read counter: sees 5", None, None, False),
        (158, None, None, "read counter: sees 5", False),
        (204, "write 5 + 1 = 6", "counter = 6", None, False),
        (250, None, "counter = 6", "write 5 + 1 = 6", False),
        (296, None, "counter should be 7: one update was LOST", None, True),
    ]
    for y, a, c, bb, bad in rows:
        if a:
            b.append(box(30, y, 200, 34, [a], "lidar", size=12.5, bold_first=False))
        if bb:
            b.append(box(490, y, 200, 34, [bb], "imu", size=12.5, bold_first=False))
        if c:
            fill, stroke = ("#fee2e2", "#dc2626") if bad else B.PALETTE["map"]
            wide = 270 if bad else 150
            b.append(f'<rect x="{360 - wide / 2}" y="{y}" width="{wide}" height="34" rx="7" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
            b.append(label(360, y + 22, c, "middle", 12.5, "#7f1d1d" if bad else "#0f172a", "600"))
    b.append(arrow([(10, 70), (10, 330)], color="#94a3b8"))
    b.append(label(18, 344, "time", "start", 12, "#64748b", "400"))
    return svg(720, 356, "".join(b))


def click_figure():
    return B.click_diagram().replace('width="92%"', 'width="78%"')


FIGS = {
    "arch": (arch_diagram, "The whole program on one page: processes, threads, shared structures, and where the hardware sits."),
    "packet": (B.packet_diagram, "What a LiDAR packet looks like in memory: this is what packets.c turns into numbers."),
    "ring": (ring_diagram, "A ring buffer is an ordinary array plus two numbers. Nothing is ever moved; the head just walks forward and wraps."),
    "race": (race_diagram, "Why a plain shared counter loses updates: both threads read the old value before either writes."),
    "click": (click_figure, "What buttons.c decides from the debounced button states (every reading must hold for 30 ms to count)."),
}

# ── assembling the document ─────────────────────────────────────────────────────────────────────
EXTRA_CSS = """
.pb { break-after: page; }
h1 { margin-top: 0; }
figure svg { max-width: 100%; }
table { font-size: 9.2pt; }
pre { font-size: 8pt; }
.cover-sub { color: #475569; font-size: 11.5pt; margin: -2pt 0 10pt; }
"""


def expand(template):
    vals = values()

    def sub(m):
        kind, rest = m.group(1), m.group(2)
        parts = rest.split(":")
        if kind == "loc":
            return p_loc(parts[0], ":".join(parts[1:]))
        if kind == "func":
            return p_func(parts[0], parts[1])
        if kind == "lines":
            return p_lines(parts[0], ":".join(parts[1:-1]), parts[-1])
        if kind == "src":
            return p_src(parts[0])
        if kind == "out":
            return p_out(parts[0])
        if kind == "v":
            return vals[parts[0]]
        raise SystemExit("unknown placeholder " + m.group(0))

    return re.sub(r"\{\{(\w+):([^}]*)\}\}", sub, template)


def main():
    tpl = open(os.path.join(HERE, "lesson.md.in"), encoding="utf-8").read()
    md = expand(tpl)
    tmp_md = os.path.join(HERE, "_lesson_expanded.md")
    with open(tmp_md, "w", encoding="utf-8") as f:
        f.write(md)
    B.CSS += EXTRA_CSS
    page = B.render(tmp_md)
    os.remove(tmp_md)

    def fig(m):
        build, cap = FIGS[m.group(1)]
        return f"<figure>{build()}<figcaption>{cap}</figcaption></figure>"

    page = re.sub(r"<p>@@FIG:(\w+)@@</p>", fig, page)
    page = page.replace("<p>@@PAGEBREAK@@</p>", '<div class="pb"></div>')
    page = re.sub(r"<title>.*?</title>", "<title>Embedded C through the LiDAR scanner</title>", page)
    left = re.findall(r"@@\w+", page) + re.findall(r"\{\{\w+:", page)
    if left:
        raise SystemExit("unexpanded placeholders: " + ", ".join(left))

    os.makedirs(B.OUT, exist_ok=True)
    html_path = os.path.join(B.OUT, "13_embedded_c_lesson.html")
    pdf_path = os.path.join(B.OUT, "13_embedded_c_lesson.pdf")
    with open(html_path, "w", encoding="utf-8") as f:
        f.write(page)
    subprocess.run([B.find_browser(), "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
                    f"--print-to-pdf={pdf_path}", "file:///" + html_path.replace("\\", "/")],
                   check=True, capture_output=True, timeout=180)
    os.remove(html_path)
    print("wrote", pdf_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
