#!/usr/bin/env python3
"""Clean a SolidWorks-exported URDF so Isaac Sim's URDF importer can use it.

What it fixes (and prints a report of every change):
  1. Robot name with spaces            -> "taurus"
  2. package://<name with spaces>/meshes/X.STL -> meshes/X.STL (relative path)
  3. Joint limits with effort=0 / velocity=0   -> placeholder values
  4. Joints with lower == upper (locked)       -> placeholder +/-limit
  5. "continuous" joints                       -> revolute with placeholder limits

The placeholder values are NOT real Taurus specs. They only make the model
movable for testing. Replace them with your own values later.

Usage:
  python3 prep_urdf.py --urdf "/path/to/URDF Attempt 1/urdf/model.urdf" \
                       --dst  /path/to/mimicTaur/taurus_description
Optional: --meshes <dir>  (default: <urdf dir>/../meshes, then <urdf dir>/meshes)
Only the Python standard library is needed.
"""
import argparse
import shutil
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

PLACEHOLDER_LIMIT_RAD = 1.57   # +/- limit for locked/continuous joints
PLACEHOLDER_EFFORT = 100.0     # N*m
PLACEHOLDER_VELOCITY = 3.0     # rad/s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", required=True, type=Path)
    ap.add_argument("--dst", required=True, type=Path)
    ap.add_argument("--meshes", type=Path, default=None)
    ap.add_argument("--name", default="taurus")
    args = ap.parse_args()

    urdf_path = args.urdf.resolve()
    if not urdf_path.is_file():
        sys.exit(f"URDF not found: {urdf_path}")

    meshes_src = args.meshes
    if meshes_src is None:
        for cand in (urdf_path.parent.parent / "meshes", urdf_path.parent / "meshes"):
            if cand.is_dir():
                meshes_src = cand
                break
    if meshes_src is None or not meshes_src.is_dir():
        sys.exit("Could not find the meshes folder. Pass it with --meshes.")

    tree = ET.parse(urdf_path)  # handles the CRLF line endings
    root = tree.getroot()
    report = []

    old_name = root.get("name")
    root.set("name", args.name)
    report.append(f"robot name: '{old_name}' -> '{args.name}'")

    # --- mesh paths -------------------------------------------------------
    missing = []
    n_mesh = 0
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename", "")
        base = fn.replace("\\", "/").split("/")[-1]
        mesh.set("filename", f"meshes/{base}")
        n_mesh += 1
        if not (meshes_src / base).is_file():
            missing.append(base)
    report.append(f"rewrote {n_mesh} mesh paths to relative 'meshes/<file>'")
    if missing:
        print("WARNING: mesh files referenced but not found in", meshes_src)
        for m in sorted(set(missing)):
            print("   ", m)

    # --- joints -----------------------------------------------------------
    for j in root.iter("joint"):
        name, jtype = j.get("name"), j.get("type")
        if jtype == "fixed":
            continue
        limit = j.find("limit")
        if jtype == "continuous":
            j.set("type", "revolute")
            report.append(f"{name}: continuous -> revolute")
            if limit is None:
                limit = ET.SubElement(j, "limit")
                limit.set("lower", str(-PLACEHOLDER_LIMIT_RAD))
                limit.set("upper", str(PLACEHOLDER_LIMIT_RAD))
                report.append(f"{name}: added placeholder limits +/-{PLACEHOLDER_LIMIT_RAD} rad")
        if limit is None:
            continue
        lo = float(limit.get("lower", 0))
        hi = float(limit.get("upper", 0))
        if lo == hi:
            limit.set("lower", str(-PLACEHOLDER_LIMIT_RAD))
            limit.set("upper", str(PLACEHOLDER_LIMIT_RAD))
            report.append(f"{name}: locked (lower==upper=={lo}) -> +/-{PLACEHOLDER_LIMIT_RAD} rad")
        if float(limit.get("effort", 0)) <= 0:
            limit.set("effort", str(PLACEHOLDER_EFFORT))
            report.append(f"{name}: effort 0 -> {PLACEHOLDER_EFFORT}")
        if float(limit.get("velocity", 0)) <= 0:
            limit.set("velocity", str(PLACEHOLDER_VELOCITY))
            report.append(f"{name}: velocity 0 -> {PLACEHOLDER_VELOCITY}")

    # --- write output -----------------------------------------------------
    dst = args.dst.resolve()
    (dst / "meshes").mkdir(parents=True, exist_ok=True)
    for f in meshes_src.iterdir():
        if f.is_file():
            shutil.copy2(f, dst / "meshes" / f.name)
    out_urdf = dst / f"{args.name}.urdf"
    if hasattr(ET, "indent"):  # added in Python 3.9; purely cosmetic
        ET.indent(tree)
    tree.write(out_urdf, encoding="utf-8", xml_declaration=True)

    print(f"\nWrote {out_urdf}")
    print(f"Copied meshes to {dst / 'meshes'}\n")
    print("Changes made:")
    for line in report:
        print("  -", line)


if __name__ == "__main__":
    main()
