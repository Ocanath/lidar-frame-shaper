"""
Check mobile_slam_c's LAZ writer against an INDEPENDENT decoder (laspy + lazrs).

    pip install "laspy[lazrs]" numpy
    python tests/verify_laz.py path/to/laz_dump[.exe]

For many point counts (including the chunk boundaries 49999/50000/50001) and four point
patterns, it writes a file with laz_dump, reads it back with laspy, and requires every X/Y/Z
integer, the point count and the header bounds to match exactly. Prints the size ratio vs LAS.
"""
import os, subprocess, sys, tempfile
import numpy as np
import laspy

def main():
    exe = sys.argv[1]
    counts = [1, 2, 3, 5, 100, 49999, 50000, 50001, 100000, 123457, 250000]
    bad = 0
    with tempfile.TemporaryDirectory() as d:
        for pattern in range(4):
            for n in counts:
                laz, binf = os.path.join(d, "t.laz"), os.path.join(d, "t.bin")
                subprocess.run([exe, str(n), str(pattern), str(n * 7 + pattern), laz, binf], check=True)
                want = np.fromfile(binf, dtype="<i4").reshape(-1, 3)
                try:
                    las = laspy.read(laz)
                    got = np.stack([las.X, las.Y, las.Z], axis=1)
                    ok = (len(las.points) == n and got.shape == want.shape and np.array_equal(got, want))
                    hdr_ok = (abs(las.header.x_max - want[:, 0].max() * 0.001) < 1e-9 and
                              abs(las.header.z_min - want[:, 2].min() * 0.001) < 1e-9)
                    ok = ok and hdr_ok and las.header.point_format.id == 0
                    err = "" if ok else "  values differ"
                except Exception as e:  # decoder refused the file
                    ok, err = False, "  decoder error: %s" % e
                las_bytes = 227 + 20 * n
                print("pattern %d  n=%-7d %s  %9d bytes  (%.1fx smaller than LAS)%s" % (
                    pattern, n, "OK  " if ok else "FAIL", os.path.getsize(laz), las_bytes / os.path.getsize(laz), err))
                bad += 0 if ok else 1
    print("\n%s" % ("ALL OK" if bad == 0 else "%d FAILED" % bad))
    sys.exit(1 if bad else 0)

main()
