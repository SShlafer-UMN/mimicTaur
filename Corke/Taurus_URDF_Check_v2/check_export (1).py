"""Check a Taurus URDF export and print a PASS / FAIL report.

    python check_export.py "path\\to\\export folder"

The report is also saved to results/check_report.txt.
"""
import argparse
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree

from taurus_urdf import (RESULTS, arm_ends, exact_fk, find_urdf, joint_axis, joint_names, load_corke,
                         load_meshes, mesh_path, package_names, placed, side_of)

GAP_MM = 5.0          # parts closer than this count as connected
MATCH_MM = 0.1        # Corke and the URDF must agree to within this

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("export", help="export folder, or the .urdf file")
args = ap.parse_args()

urdf = find_urdf(args.export)
root = ET.parse(urdf).getroot()
lines, fails, warns = [], [], []


def out(text=""):
    lines.append(text)
    print(text)


def fail(msg):
    fails.append(msg)
    out(f"  FAIL  {msg}")


def warn(msg):
    warns.append(msg)
    out(f"  warn  {msg}")


def ok(msg):
    out(f"  ok    {msg}")


out(f"URDF:  {urdf}")
out(f"Robot: {root.get('name')}")

# 1. Name
out("\n1. Name")
pkgs = package_names(urdf)
bad = [n for n in pkgs + [root.get("name", "")] if " " in n]
if bad:
    fail(f"name has spaces: '{bad[0]}'. The Corke toolbox refuses it. Save the export as e.g. 'taurus'.")
else:
    ok(f"package name '{', '.join(pkgs)}' has no spaces")

# 2. Meshes
out("\n2. Meshes")
mesh_files = [m.get("filename") for m in root.iter("mesh")]
missing = [f for f in mesh_files if not mesh_path(f, urdf).exists()]
if missing:
    fail(f"{len(missing)} of {len(mesh_files)} mesh files missing, e.g. {missing[0]}")
else:
    ok(f"all {len(mesh_files)} mesh references found")
meshes = load_meshes(root, urdf)
empty = sorted({l.get("name") for l in root.findall("link") if l.find("visual/geometry/mesh") is not None}
               - set(meshes) - {Path(mesh_path(f, urdf)).stem for f in missing})
if empty:
    warn(f"empty mesh (no part in the link): {', '.join(empty)}")
if meshes:
    biggest = max(np.ptp(m.vertices, 0).max() for m in meshes.values())
    if biggest > 2:
        fail(f"largest part is {biggest:.1f} units across: meshes look like mm, not m")
    else:
        ok(f"units look like metres (largest part {biggest:.3f} m)")
by_content = {}
for f in sorted(set(mesh_path(f, urdf) for f in mesh_files)):
    if f.exists():
        by_content.setdefault(f.read_bytes(), []).append(f.stem)
for same in (v for v in by_content.values() if len(v) > 1):
    warn(f"identical mesh files {', '.join(same)}: is one part used in two links?")

# a part that shows up inside several links' meshes (e.g. the head exported into every arm link)
pieces = {}
for link, m in meshes.items():
    for body in m.split(only_watertight=False):
        if len(body.faces) > 50:
            pieces.setdefault((len(body.faces), round(body.area, 6)), set()).add(link)
for links in pieces.values():
    if len(links) >= 3:
        whole = [n for n, m in meshes.items() if n in links and len(m.split(only_watertight=False)) == 1]
        source = f" (it is the whole of {whole[0]})" if whole else ""
        fail(f"the same part is inside {len(links)} link meshes{source}: {', '.join(sorted(links))}")

# 3. Joints and limits
out("\n3. Joints and limits")
movable = [j for j in root.findall("joint") if j.get("type") != "fixed"]
out(f"  {'joint':8s} {'type':11s} {'lower':>8s} {'upper':>8s} {'effort':>7s} {'vel':>5s}")
zero_effort = []
for j in movable:
    lim = j.find("limit")
    lo = float(lim.get("lower", "nan")) if lim is not None else np.nan
    hi = float(lim.get("upper", "nan")) if lim is not None else np.nan
    eff = float(lim.get("effort", 0)) if lim is not None else 0.0
    vel = float(lim.get("velocity", 0)) if lim is not None else 0.0
    shown = (f"{np.degrees(lo):7.1f}°", f"{np.degrees(hi):7.1f}°") if np.isfinite(lo) else ("-", "-")
    out(f"  {j.get('name'):8s} {j.get('type'):11s} {shown[0]:>8s} {shown[1]:>8s} {eff:7.1f} {vel:5.1f}")
    if j.get("type") == "continuous":
        fail(f"{j.get('name')} is continuous (no limits): make it revolute with real limits")
    elif np.isfinite(lo) and hi < lo:
        fail(f"{j.get('name')} limits are reversed (lower {np.degrees(lo):.0f}° is above upper {np.degrees(hi):.0f}°)")
    elif np.isfinite(lo) and hi - lo < 1e-9:
        fail(f"{j.get('name')} is locked (limits {np.degrees(lo):.0f}° to {np.degrees(hi):.0f}°)")
    if eff == 0 or vel == 0:
        zero_effort.append(j.get("name"))
if zero_effort:
    warn(f"effort or velocity is 0 on {len(zero_effort)} joints (Isaac's joint drives need values)")
for side, prefix in (("left", "qL"), ("right", "qR")):
    names = [j.get("name") for j in movable if side_of(j.get("name")) == side]
    expected = [f"{prefix}{i}" for i in range(1, 8)]
    if len(names) != 7:
        warn(f"{side} arm has {len(names)} movable joints, expected 7")
    elif sorted(names) != sorted(expected):
        warn(f"{side} arm joint names {names} differ from {expected}")
    else:
        ok(f"{side} arm: 7 joints named {prefix}1..{prefix}7")

# 4. Joint axes
out("\n4. Joint axes")
tilted = [(j.get("name"), joint_axis(j)) for j in movable if np.sum(np.abs(joint_axis(j)) > 1e-6) != 1]
for name, a in tilted:
    fail(f"{name} axis {np.round(a, 3)} is not along x, y or z (the Corke toolbox gets this wrong)")
if not tilted:
    ok("every joint axis is along x, y or z")

# 5. Is the robot in one piece?
out("\n5. Do the parts connect at the zero pose?")
world = exact_fk(root)
placed_v = {n: placed(m, world[n]) for n, m in meshes.items()}
if not placed_v:
    warn("no meshes to check")
for j in root.findall("joint"):
    p, c = j.find("parent").get("link"), j.find("child").get("link")
    if p in placed_v and c in placed_v:
        gap = cKDTree(placed_v[p]).query(placed_v[c])[0].min() * 1000
        (fail if gap > GAP_MM else ok)(f"{j.get('name'):7s} {p} -> {c}: gap {gap:.1f} mm")

# 6. Corke toolbox vs the URDF
out("\n6. Does the Corke toolbox read it correctly?")
try:
    robot = load_corke(urdf)
except Exception as e:  # noqa: BLE001
    fail(f"toolbox could not load the URDF: {e}")
    robot = None
if robot is not None:
    names = joint_names(robot)
    rng = np.random.default_rng(0)
    worst = 0.0
    for q in [np.zeros(robot.n)] + [rng.uniform(-1, 1, robot.n) for _ in range(5)]:
        W = exact_fk(root, dict(zip(names, q)))
        T = robot.fkine_all(q)
        worst = max(worst, max(np.linalg.norm(T[l.number].t - W[l.name][:3, 3]) for l in robot.links) * 1000)
    if worst > MATCH_MM:
        fail(f"toolbox and URDF disagree by up to {worst:.1f} mm")
    else:
        ok(f"toolbox matches the URDF (largest difference {worst:.4f} mm)")

    out("\n7. Gripper positions at the zero pose (base frame, m)")
    ends = arm_ends(robot)
    pos = {}
    for e in ends:
        p = world[e][:3, 3]
        pos[e] = p
        out(f"        {e:12s} x={p[0]:+.3f}  y={p[1]:+.3f}  z={p[2]:+.3f}")
    left = [e for e in ends if e.startswith("L_")]
    right = [e for e in ends if e.startswith("R_")]
    if left and right:
        L, R = pos[left[0]], pos[right[0]]
        off = max(abs(L[0] - R[0]), abs(L[1] + R[1]), abs(L[2] - R[2])) * 1000
        if off > 10:
            warn(f"left and right grippers are not mirror images ({off:.0f} mm apart from mirrored)")
        else:
            ok("left and right grippers mirror each other")

out("\n" + "=" * 60)
if fails:
    out(f"RESULT: FAIL  ({len(fails)} problems, {len(warns)} warnings)")
else:
    out(f"RESULT: PASS  ({len(warns)} warnings)")
(RESULTS / "check_report.txt").write_text("\n".join(lines), encoding="utf-8")
print(f"Report saved to {RESULTS / 'check_report.txt'}")
sys.exit(1 if fails else 0)
