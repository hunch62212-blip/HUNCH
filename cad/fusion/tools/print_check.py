#!/usr/bin/env python3
"""print_check.py - check every exported STL against a printer bed and write the print manifest.

Stdlib only (no trimesh/numpy). Reads binary or ASCII STL, reports size, best print orientation, bed fit,
watertightness, volume and a rough filament/time estimate, then writes PRINT_MANIFEST.csv/.md and
(optionally) stages the files in print order.

  python3 cad/fusion/tools/print_check.py                       # bed from params.csv (250x250x250)
  python3 cad/fusion/tools/print_check.py --bed 220 220 250     # smaller printer
  python3 cad/fusion/tools/print_check.py --bigbed              # 600x400x900 (2x4 ft class machine)
  python3 cad/fusion/tools/print_check.py --stage               # also copy STLs to out/print/NN_group/

Material rules (user prints in PLA): PLA softens near 55-60 C and creeps under load, so parts that sit by the
motors, motor clamps, wheel hubs and bushings are marked PETG/ASA. Edit RULES below to change this.
"""
import argparse
import csv
import itertools
import math
import os
import shutil
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FUSION = os.path.dirname(HERE)
STL_DIR = os.path.join(FUSION, "out", "stl")
OUT_DIR = os.path.join(FUSION, "out", "print")
PARAMS = os.path.join(FUSION, "params.csv")

# (name fragment, print-order group, material, infill %, note). First match wins.
RULES = [
    ("FIT_COUPON", "01_coupon", "PLA", 20, "PRINT FIRST. Check pegs fit the holes with clr_slip; retune it in params.csv if loose or tight."),
    ("MOTOR_MOUNT", "02_motor_mounts", "PETG/ASA", 60, "Sits against a warm motor. PLA will creep."),
    ("V5_CLAMP", "02_motor_mounts", "PETG/ASA", 60, "V5 motor clamp. Print the fit test first, dimensions are [VERIFY]."),
    ("V5_HUB", "02_motor_mounts", "PETG/ASA", 60, "Wheel hub on the motor shaft."),
    ("IDLER", "03_rocker_bogie", "PETG/ASA", 50, "Bearing hub; takes wheel loads."),
    ("BUSH", "03_rocker_bogie", "PETG/ASA", 60, "Pivot bushing; wear part, print spares."),
    ("BOGIE_SPACER", "03_rocker_bogie", "PLA", 50, "Structural."),
    ("CORNER_BRKT", "03_rocker_bogie", "PLA", 50, "Structural joint bracket."),
    ("JOINT_BLOCK", "03_rocker_bogie", "PLA", 50, "Structural."),
    ("FOOT", "03_rocker_bogie", "PLA", 30, ""),
    ("TUB_ANGLE", "04_chassis", "PLA", 40, ""),
    ("BATTERY", "04_chassis", "PLA", 30, "Keep away from the battery terminals when hot."),
    ("ELEC", "04_chassis", "PLA", 30, ""),
    ("BALLAST", "04_chassis", "PLA", 30, ""),
    ("LIDAR", "05_sensors", "PLA", 40, "Mount must be rigid; check LiDAR is level after assembly."),
    ("SENSOR", "05_sensors", "PLA", 40, ""),
    ("FIDUCIAL", "05_sensors", "PLA", 100, "Flat marker plate."),
    ("TOF_MOUNT", "05_sensors", "PLA", 40, ""),
    ("PIN_", "06_arm_cargo", "PETG/ASA", 80, "Load-bearing pin."),
    ("HOOK", "06_arm_cargo", "PETG/ASA", 60, "Cargo hook."),
    ("", "06_arm_cargo", "PLA", 40, "Optional arm / cargo part."),
]
FILAMENT_G_PER_CM3 = {"PLA": 1.24, "PETG/ASA": 1.25}
G_PER_HOUR = 12.0   # rough: moderate speed, 0.2 mm layers, 0.4 mm nozzle
WALL_FRACTION = 0.35  # share of volume printed solid (walls, top/bottom); rest follows infill


def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84 and 84 + struct.unpack_from("<I", data, 80)[0] * 50 == len(data):
        n = struct.unpack_from("<I", data, 80)[0]
        tris = []
        for i in range(n):
            v = struct.unpack_from("<12fH", data, 84 + 50 * i)
            tris.append((v[3:6], v[6:9], v[9:12]))
        return tris
    tris, cur = [], []
    for line in data.decode("ascii", "ignore").splitlines():
        s = line.split()
        if s[:1] == ["vertex"]:
            cur.append(tuple(float(x) for x in s[1:4]))
            if len(cur) == 3:
                tris.append(tuple(cur)); cur = []
    return tris


def analyse(tris):
    xs = [v[0] for t in tris for v in t]; ys = [v[1] for t in tris for v in t]; zs = [v[2] for t in tris for v in t]
    dims = (max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
    vol = 0.0
    edges = {}
    degenerate = 0
    for a, b, c in tris:
        vol += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
        ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2]); ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
        cr = (ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0])
        if cr[0] ** 2 + cr[1] ** 2 + cr[2] ** 2 < 1e-12:
            degenerate += 1
        k = [tuple(round(x, 3) for x in v) for v in (a, b, c)]
        for p, q in ((k[0], k[1]), (k[1], k[2]), (k[2], k[0])):
            e = (p, q) if p < q else (q, p)
            edges[e] = edges.get(e, 0) + 1
    open_edges = sum(1 for n in edges.values() if n != 2)
    return dims, abs(vol) / 1000.0, open_edges, degenerate   # volume in cm3 if units are mm


def best_orientation(dims, bed):
    """Lay the part so its smallest dimension is the height when that fits; try all 6 axis orderings."""
    best = None
    for perm in itertools.permutations(range(3)):
        x, y, z = (dims[i] for i in perm)
        if x <= bed[0] and y <= bed[1] and z <= bed[2] or (y <= bed[0] and x <= bed[1] and z <= bed[2]):
            if best is None or z < best[1][2]:
                best = (perm, (x, y, z))
    return best


def load_bed():
    bed = [250.0, 250.0, 250.0]
    try:
        with open(PARAMS, newline="") as f:
            for r in csv.DictReader(f):
                if r["Name"] == "bed_max":
                    bed[0] = bed[1] = float(r["Value"])
                if r["Name"] == "bed_z":
                    bed[2] = float(r["Value"])
    except OSError:
        pass
    return bed


def rule_for(name):
    for frag, group, mat, infill, note in RULES:
        if frag in name:
            return group, mat, infill, note
    return RULES[-1][1:]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bed", nargs=3, type=float, metavar=("X", "Y", "Z"), help="bed size in mm")
    ap.add_argument("--bigbed", action="store_true", help="large-format machine, 600 x 400 x 900")
    ap.add_argument("--stl", default=STL_DIR)
    ap.add_argument("--out", default=OUT_DIR)
    ap.add_argument("--stage", action="store_true", help="copy STLs into out/print/NN_group/")
    a = ap.parse_args()
    bed = [600.0, 400.0, 900.0] if a.bigbed else (a.bed or load_bed())
    if not os.path.isdir(a.stl):
        sys.exit("no STL folder: " + a.stl)
    rows, bad = [], 0
    for fn in sorted(os.listdir(a.stl)):
        if not fn.lower().endswith(".stl"):
            continue
        name = fn[:-4]
        tris = read_stl(os.path.join(a.stl, fn))
        if not tris:
            rows.append(dict(part=name, group="?", material="?", note="EMPTY STL", fits="NO", status="FAIL"))
            bad += 1
            continue
        dims, cm3, open_e, degen = analyse(tris)
        group, mat, infill, note = rule_for(name)
        o = best_orientation(dims, bed)
        mass = cm3 * (WALL_FRACTION + (1 - WALL_FRACTION) * infill / 100.0) * FILAMENT_G_PER_CM3.get(mat, 1.24)
        flags = []
        if max(dims) > 1000 or max(dims) < 1:
            flags.append("UNITS? size %.1f" % max(dims))
        if o is None:
            flags.append("TOO BIG for bed: split it")
        if open_e:
            flags.append("%d open edges (not watertight, slicer may repair)" % open_e)
        if degen:
            flags.append("%d degenerate triangles" % degen)
        axes = "XYZ"
        orient = "as exported" if o and o[0] == (0, 1, 2) else ("height = %s axis" % axes[o[0][2]] if o else "-")
        status = "FAIL" if o is None or (max(dims) > 1000 or max(dims) < 1) else ("WARN" if flags else "OK")
        bad += status == "FAIL"
        rows.append(dict(part=name, group=group, material=mat, infill=infill, x=round(dims[0], 1), y=round(dims[1], 1),
                         z=round(dims[2], 1), orientation=orient, volume_cm3=round(cm3, 1), grams=round(mass, 0),
                         hours=round(mass / G_PER_HOUR, 1), supports="check in slicer" if min(dims) < 0.2 * max(dims) or note.startswith("Cargo") else "likely none",
                         fits="yes" if o else "NO", status=status, note="; ".join(x for x in [note] + flags if x)))
    rows.sort(key=lambda r: (r["group"], r["part"]))
    os.makedirs(a.out, exist_ok=True)
    cols = ["group", "part", "material", "infill", "x", "y", "z", "orientation", "volume_cm3", "grams", "hours", "supports", "fits", "status", "note"]
    with open(os.path.join(a.out, "PRINT_MANIFEST.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, cols, extrasaction="ignore"); w.writeheader(); w.writerows(rows)
    tot_g = sum(r.get("grams", 0) or 0 for r in rows); tot_h = sum(r.get("hours", 0) or 0 for r in rows)
    with open(os.path.join(a.out, "PRINT_MANIFEST.md"), "w") as f:
        f.write("# Print manifest\n\nBed %.0f x %.0f x %.0f mm. %d parts, about %.0f g, about %.0f h (rough: %.0f g/h).\n" % (bed[0], bed[1], bed[2], len(rows), tot_g, tot_h, G_PER_HOUR))
        f.write("Print the fit coupon first. PETG/ASA parts sit near warm motors; PLA softens near 55-60 C.\n\n")
        grp = None
        for r in rows:
            if r["group"] != grp:
                grp = r["group"]; f.write("\n## %s\n\n| Part | Material | Infill | Size mm | Orientation | g | h | Status | Note |\n|---|---|---|---|---|---|---|---|---|\n" % grp)
            f.write("| %s | %s | %s%% | %sx%sx%s | %s | %s | %s | %s | %s |\n" % (r["part"], r["material"], r.get("infill", ""), r.get("x", ""), r.get("y", ""), r.get("z", ""), r.get("orientation", ""), r.get("grams", ""), r.get("hours", ""), r["status"], r["note"]))
    import json
    json.dump({"bed": bed, "parts": rows}, open(os.path.join(a.out, "PRINT_MANIFEST.json"), "w"), indent=1)
    if a.stage:
        for r in rows:
            d = os.path.join(a.out, r["group"]); os.makedirs(d, exist_ok=True)
            shutil.copy2(os.path.join(a.stl, r["part"] + ".stl"), d)
    n_ok = sum(r["status"] == "OK" for r in rows); n_warn = sum(r["status"] == "WARN" for r in rows)
    print("bed %.0fx%.0fx%.0f | %d parts: %d OK, %d warn, %d FAIL | ~%.0f g, ~%.0f h" % (bed[0], bed[1], bed[2], len(rows), n_ok, n_warn, bad, tot_g, tot_h))
    for r in rows:
        if r["status"] != "OK":
            print("  %-5s %-45s %s" % (r["status"], r["part"], r["note"]))
    print("wrote", os.path.join(a.out, "PRINT_MANIFEST.md"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
