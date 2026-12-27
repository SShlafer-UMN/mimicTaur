"""Move each joint yourself: the robot in the Corke toolbox's browser viewer, one slider per joint.

    python sliders.py "path\\to\\export folder"
    python sliders.py "path\\to\\export folder" --arm left

Stop with Ctrl+C. Joints the URDF leaves locked (0 to 0) or unlimited get a +/-90 degree
slider marked as such, so they can still be moved here. Nothing is saved or changed.
"""
import argparse
import time

import numpy as np
import swift

from taurus_urdf import arm_ends, find_urdf, home_pose, joint_names, load_corke, open_swift, side_of

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("export", help="export folder, or the .urdf file")
ap.add_argument("--arm", choices=["left", "right", "both"], default="both")
ap.add_argument("--seconds", type=float, default=0, help=argparse.SUPPRESS)
args = ap.parse_args()

robot = load_corke(find_urdf(args.export))
names = joint_names(robot)
robot.q = home_pose(robot)
env = open_swift(robot)

env.add(swift.Label(f"{robot.name}: {robot.n} joints"))
readouts = {e: swift.Label(e) for e in arm_ends(robot)}
for label in readouts.values():
    env.add(label)


def mover(j):
    def move(value):
        robot.q[j] = np.radians(float(value))
    return move


for j, name in enumerate(names):
    if args.arm != "both" and side_of(name) != args.arm:
        continue
    lo, hi = robot.qlim[:, j]
    note = ""
    if not (np.isfinite(lo) and np.isfinite(hi)):
        lo, hi, note = -np.pi / 2, np.pi / 2, " (no limits in URDF)"
    elif hi - lo < 1e-9:
        lo, hi, note = -np.pi / 2, np.pi / 2, " (locked in URDF)"
    env.add(swift.Slider(mover(j), min=round(np.degrees(lo)), max=round(np.degrees(hi)), step=1,
                         value=round(np.degrees(robot.q[j])), label=name + note, unit="&#176;"))

print("Viewer open in your browser. Ctrl+C here to stop.")
start = time.time()
try:
    while not (args.seconds and time.time() - start > args.seconds):
        for e, label in readouts.items():
            p = robot.fkine(robot.q, end=e).t
            label.label = f"{e}:  x {p[0]:+.3f}   y {p[1]:+.3f}   z {p[2]:+.3f} m"
        env.step(0.05)
except KeyboardInterrupt:
    pass
