"""Move every joint one at a time through its range, in the Corke toolbox's browser viewer.

    python sweep.py "path\\to\\export folder"
    python sweep.py "path\\to\\export folder" --arm left
    python sweep.py "path\\to\\export folder" --record sweep      (also saves a .webm video)

Each joint goes home -> lower limit -> upper limit -> home. Locked joints (0 to 0) are skipped.
"""
import argparse

import numpy as np
import roboticstoolbox as rtb

from taurus_urdf import RESULTS, find_urdf, home_pose, joint_names, load_corke, open_swift, side_of

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("export", help="export folder, or the .urdf file")
ap.add_argument("--arm", choices=["left", "right", "both"], default="both")
ap.add_argument("--seconds", type=float, default=2.0, help="time for each move")
ap.add_argument("--record", help="video file name, without extension")
ap.add_argument("--dry-run", action="store_true", help="list the moves without opening the viewer")
args = ap.parse_args()

dt = 0.03
robot = load_corke(find_urdf(args.export))
names = joint_names(robot)
home = home_pose(robot)
steps = max(2, int(args.seconds / dt))

moves, skipped = [], []
for j, name in enumerate(names):
    if args.arm != "both" and side_of(name) != args.arm:
        continue
    lo, hi = robot.qlim[:, j]
    lo, hi = max(lo, -np.pi), min(hi, np.pi)
    if hi - lo < 1e-9:
        skipped.append(name)
        continue
    margin = 0.05 * (hi - lo)
    q_from = home.copy()
    for label, target in (("lower", lo + margin), ("upper", hi - margin), ("home", home[j])):
        q_to = home.copy()
        q_to[j] = target
        moves.append((f"{name} -> {label} ({np.degrees(target):.0f}°)", rtb.jtraj(q_from, q_to, steps).q))
        q_from = q_to

print(f"{len(moves)} moves, about {len(moves) * args.seconds:.0f} s")
if skipped:
    print(f"Skipped (locked in the URDF): {', '.join(skipped)}")
if args.dry_run or not moves:
    for label, _ in moves:
        print("  " + label)
    raise SystemExit

robot.q = home
env = open_swift(robot)
if args.record:
    env.start_recording(str(RESULTS / args.record), 1 / dt)
for label, path in moves:
    print(label)
    for q in path:
        robot.q = q
        env.step(dt)
if args.record:
    env.stop_recording()
    print(f"Video saved as {RESULTS / args.record}.webm (if not, check your browser's downloads)")
print("Done. Ctrl+C to close.")
env.hold()
