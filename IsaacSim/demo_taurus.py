"""Demo: move the Taurus left arm, then the right arm, in a loop (GUI).

No checks, no report. It opens the window and starts moving right away.
Each arm goes neutral -> pose A -> pose B -> neutral, with smooth easing.
The other arm stays at its zero pose. Close the window to quit.

Written for Isaac Lab 2.3 / Isaac Sim 5.1, like check_taurus_usd.py.
"""
import argparse
import math
import time

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--usd", required=True, help="path to taurus.usd")
parser.add_argument("--left", default=None, help="left-arm joint names, comma separated (default: auto-detect)")
parser.add_argument("--right", default=None, help="right-arm joint names, comma separated (default: auto-detect)")
parser.add_argument("--speed", type=float, default=1.0, help="2.0 = twice as fast")
parser.add_argument("--amp", type=float, default=1.0, help="scale all poses (0.5 = half the swing)")
parser.add_argument("--eye", type=float, nargs=3, default=[2.0, 2.0, 1.2], help="camera position")
parser.add_argument("--target", type=float, nargs=3, default=[0.0, 0.0, 0.2], help="camera looks at")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()

simulation_app = AppLauncher(args).app  # must come before other isaac imports

import re  # noqa: E402
import sys  # noqa: E402

import torch  # noqa: E402
import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.assets import Articulation, ArticulationCfg  # noqa: E402

# Poses in degrees, one value per arm joint in order (reused if an arm has more joints). Edit freely.
POSE_A = [30, 35, -30, 40, 30, -35, 40]
POSE_B = [-30, -35, 30, -40, -30, 35, -40]

MOVE_SECONDS = 3.0   # time for each transition (before --speed)
HOLD_SECONDS = 0.4   # pause at the end of each transition
SIM_DT = 1.0 / 120.0

sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=SIM_DT, device=args.device))
sim.set_camera_view(args.eye, args.target)
light = sim_utils.DomeLightCfg(intensity=2500.0, color=(0.8, 0.8, 0.8))
light.func("/World/Light", light)

robot = Articulation(
    ArticulationCfg(
        prim_path="/World/Taurus",
        spawn=sim_utils.UsdFileCfg(usd_path=args.usd),
        actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=None, damping=None)},
    )
)
sim.reset()

names = list(robot.joint_names)
n = len(names)


def pick_arm(arg, pattern):
    """Joint names for one arm: from --left/--right, else matched by name pattern."""
    if arg:
        chosen = [s.strip() for s in arg.split(",") if s.strip()]
        bad = [c for c in chosen if c not in names]
        if bad:
            print(f"\nERROR: these joints are not in the robot: {bad}\nJoints found: {names}\n")
            simulation_app.close()
            sys.exit(1)
    else:
        chosen = [nm for nm in names if re.search(pattern, nm, re.I)]

    def order(nm):  # natural order: qL2 before qL10
        m = re.search(r"\d+", nm)
        return int(m.group()) if m else 0

    return sorted(chosen, key=order)


LEFT_JOINTS = pick_arm(args.left, r"^q?l\d+|^q\d+l|left")
RIGHT_JOINTS = pick_arm(args.right, r"^q?r\d+|^q\d+r|right")
print(f"\nJoints found ({n}): {names}")
print(f"Left arm : {LEFT_JOINTS}")
print(f"Right arm: {RIGHT_JOINTS}")
if not LEFT_JOINTS or not RIGHT_JOINTS or set(LEFT_JOINTS) & set(RIGHT_JOINTS):
    print("\nCould not tell the arms apart from the joint names.")
    print("Re-run with the names listed explicitly, for example:")
    print("  ./run_demo.sh --left jointA,jointB,jointC --right jointD,jointE,jointF\n")
    simulation_app.close()
    sys.exit(1)
if hasattr(robot.data, "soft_joint_pos_limits"):
    limits = robot.data.soft_joint_pos_limits[0].clone()
else:
    limits = robot.data.joint_pos_limits[0].clone()
dev = limits.device
zero = torch.zeros(n, device=dev)


def pose_vector(joint_list, degrees):
    """Full-length joint target vector with only this arm's joints set."""
    vec = torch.zeros(n, device=dev)
    for k, name in enumerate(joint_list):
        i = names.index(name)
        rad = math.radians(degrees[k % len(degrees)] * args.amp)
        vec[i] = max(limits[i, 0].item() + 0.02, min(limits[i, 1].item() - 0.02, rad))
    return vec


# Build the loop: (label, start vector, end vector) for every transition.
segments = []
for label, joints in (("LEFT", LEFT_JOINTS), ("RIGHT", RIGHT_JOINTS)):
    a, b = pose_vector(joints, POSE_A), pose_vector(joints, POSE_B)
    segments += [(label, zero, a), (label, a, b), (label, b, zero)]
seg_len = (MOVE_SECONDS + HOLD_SECONDS) / args.speed
cycle = seg_len * len(segments)

print("\nDemo running: left arm, then right arm, repeating. Close the window to quit.\n")
sim_time = 0.0
last_wall = time.perf_counter()
last_seg = -1

while simulation_app.is_running():
    # Keep simulated time in step with the wall clock, even if rendering is slow.
    now = time.perf_counter()
    n_steps = int(max(1, min(40, (now - last_wall) / SIM_DT)))
    last_wall = now

    for k in range(n_steps):
        t = sim_time % cycle
        idx = int(t // seg_len)
        local = t - idx * seg_len
        move_len = MOVE_SECONDS / args.speed
        u = min(1.0, local / move_len)
        s = 0.5 - 0.5 * math.cos(math.pi * u)  # smooth start and stop
        label, start, end = segments[idx]
        if idx != last_seg:
            if idx % 3 == 0:
                print(f"Moving the {label} arm")
            last_seg = idx
        robot.set_joint_position_target((start + (end - start) * s).unsqueeze(0))
        robot.write_data_to_sim()
        sim.step(render=(k == n_steps - 1))  # draw one frame per batch of physics steps
        robot.update(SIM_DT)
        sim_time += SIM_DT

simulation_app.close()
