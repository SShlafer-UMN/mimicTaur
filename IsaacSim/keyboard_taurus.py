"""Keyboard control of the Taurus joints in the Isaac Sim GUI.

  Y            switch arm (LEFT -> RIGHT -> OTHER joints -> ...)
  1 .. 9       select joint number within the current arm
  UP / DOWN    move the selected joint by +/- --step degrees (hold to repeat)
  0            send every joint back to zero

Click once inside the viewport first so it has keyboard focus.
The terminal prints the commanded angle and, a moment later, the angle the
physics actually reached. If those numbers change but nothing moves on screen,
the problem is the display; if the actual angle does not change, it's the physics.

Arms are detected from the joint names. If detection fails, all joints are put
in one group called ALL. Override with --left / --right (comma separated names).
"""
import argparse
import math
import time

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--usd", required=True, help="path to taurus.usd")
parser.add_argument("--left", default=None, help="left-arm joint names, comma separated")
parser.add_argument("--right", default=None, help="right-arm joint names, comma separated")
parser.add_argument("--step", type=float, default=2.0, help="degrees per key press")
parser.add_argument("--eye", type=float, nargs=3, default=[2.0, 2.0, 1.2], help="camera position")
parser.add_argument("--target", type=float, nargs=3, default=[0.0, 0.0, 0.2], help="camera looks at")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()

simulation_app = AppLauncher(args).app  # must come before other isaac imports

import re  # noqa: E402
import sys  # noqa: E402

import carb  # noqa: E402
import carb.input  # noqa: E402
import omni.appwindow  # noqa: E402
import torch  # noqa: E402
import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.assets import Articulation, ArticulationCfg  # noqa: E402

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
if hasattr(robot.data, "soft_joint_pos_limits"):
    limits = robot.data.soft_joint_pos_limits[0].clone()
else:
    limits = robot.data.joint_pos_limits[0].clone()
dev = limits.device


def natural(nm):
    m = re.search(r"\d+", nm)
    return int(m.group()) if m else 0


def pick(arg, pattern):
    if arg:
        chosen = [s.strip() for s in arg.split(",") if s.strip()]
        bad = [c for c in chosen if c not in names]
        if bad:
            print(f"\nERROR: not in the robot: {bad}\nJoints found: {names}\n")
            simulation_app.close()
            sys.exit(1)
    else:
        chosen = [nm for nm in names if re.search(pattern, nm, re.I)]
    return sorted(chosen, key=natural)


left = pick(args.left, r"^q?l\d+|^q\d+l|left")
right = pick(args.right, r"^q?r\d+|^q\d+r|right")
if left and right and not (set(left) & set(right)):
    groups = {"LEFT": left, "RIGHT": right}
    rest = [nm for nm in names if nm not in left and nm not in right]
    if rest:
        groups["OTHER"] = rest
else:
    groups = {"ALL": sorted(names, key=natural)}
group_names = list(groups)

print(f"\nJoints found ({n}): {names}")
for g, js in groups.items():
    print(f"{g:6s}: " + ", ".join(f"{i + 1}={j}" for i, j in enumerate(js)))

# commanded angle (radians) for every joint, by name
cmd = {nm: 0.0 for nm in names}
state = {"group": 0, "joint": 0, "last_key": None, "dirty": False}


def lim(nm):
    i = names.index(nm)
    return limits[i, 0].item() + 0.02, limits[i, 1].item() - 0.02


def current_name():
    js = groups[group_names[state["group"]]]
    return js[state["joint"]] if state["joint"] < len(js) else None


def announce():
    nm = current_name()
    g = group_names[state["group"]]
    if nm is None:
        print(f"[{g}] joint {state['joint'] + 1} does not exist in this group")
        return
    lo, hi = lim(nm)
    print(f"[{g}] joint {state['joint'] + 1} = {nm}: target {math.degrees(cmd[nm]):+6.1f} deg "
          f"(limits {math.degrees(lo):.0f} to {math.degrees(hi):.0f})")


DIGITS = {f"KEY_{d}": d - 1 for d in range(1, 10)}
DIGITS.update({f"NUMPAD_{d}": d - 1 for d in range(1, 10)})


def on_key(event, *unused):
    if event.type not in (carb.input.KeyboardEventType.KEY_PRESS, carb.input.KeyboardEventType.KEY_REPEAT):
        return True
    key = event.input.name
    if key == "Y" and event.type == carb.input.KeyboardEventType.KEY_PRESS:
        state["group"] = (state["group"] + 1) % len(group_names)
        state["joint"] = 0
        print(f"\nSwitched to {group_names[state['group']]} arm")
        announce()
    elif key in DIGITS and event.type == carb.input.KeyboardEventType.KEY_PRESS:
        state["joint"] = DIGITS[key]
        announce()
    elif key in ("UP", "DOWN"):
        nm = current_name()
        if nm is not None:
            lo, hi = lim(nm)
            delta = math.radians(args.step) * (1 if key == "UP" else -1)
            cmd[nm] = max(lo, min(hi, cmd[nm] + delta))
            state["last_key"], state["dirty"] = time.perf_counter(), True
            announce()
    elif key in ("KEY_0", "NUMPAD_0") and event.type == carb.input.KeyboardEventType.KEY_PRESS:
        for nm in cmd:
            cmd[nm] = 0.0
        print("\nAll joints sent to zero")
    return True


input_iface = carb.input.acquire_input_interface()
keyboard = omni.appwindow.get_default_app_window().get_keyboard()
key_sub = input_iface.subscribe_to_keyboard_events(keyboard, on_key)

print("\nKeys: Y switch arm | 1-9 pick joint | UP/DOWN move | 0 zero all")
print("Click inside the viewport once so it receives the keys.\n")
announce()

last_wall = time.perf_counter()
while simulation_app.is_running():
    now = time.perf_counter()
    n_steps = int(max(1, min(40, (now - last_wall) / SIM_DT)))
    last_wall = now

    target = torch.tensor([cmd[nm] for nm in names], device=dev).unsqueeze(0)
    robot.set_joint_position_target(target)
    for k in range(n_steps):
        robot.write_data_to_sim()
        sim.step(render=(k == n_steps - 1))
        robot.update(SIM_DT)

    # a moment after the last key press, report where the joint really is
    if state["dirty"] and state["last_key"] and time.perf_counter() - state["last_key"] > 0.8:
        nm = current_name()
        if nm is not None:
            actual = math.degrees(robot.data.joint_pos[0, names.index(nm)].item())
            print(f"        actual {nm}: {actual:+6.1f} deg (target {math.degrees(cmd[nm]):+6.1f})")
        state["dirty"] = False

simulation_app.close()
