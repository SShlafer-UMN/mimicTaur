"""Step 3: load taurus.usd in Isaac Lab and check that every joint works.

Headless (default launcher mode): runs the checks, writes a short report, exits.
GUI mode (run_check.sh gui):      same checks, then keeps the window open and
                                  slowly waves all joints so you can look at it.

Checks
  1. Scale: prints base-to-wrist distances (a mm/m mix-up shows up here).
  2. Sag:   holds the zero pose under gravity and reports how far joints drift.
  3. Per joint: commands a target, reports where it ended up, and which links
     moved. Moved links are compared against the chain order from the URDF.

Written for Isaac Lab 2.3 / Isaac Sim 5.1. A rejected field name in an error
message is the likely failure mode; send me the message.
"""
import argparse
import math

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--usd", required=True, help="path to taurus.usd")
parser.add_argument("--urdf", required=True, help="cleaned taurus.urdf (gives the link tree)")
parser.add_argument("--report", default="joint_check_report.txt")
parser.add_argument("--target_deg", type=float, default=30.0, help="test angle per joint")
parser.add_argument("--steps", type=int, default=240, help="physics steps per move")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()

simulation_app = AppLauncher(args).app  # must come before other isaac imports

import torch  # noqa: E402
import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.assets import Articulation, ArticulationCfg  # noqa: E402

# ----- kinematic tree, read from the cleaned URDF (a joint moves its child link and all descendants)
def parse_urdf(path):
    import xml.etree.ElementTree as ET
    root = ET.parse(path).getroot()
    kids, children, joints = {}, set(), []
    for j in root.findall("joint"):
        p = j.find("parent").get("link")
        c = j.find("child").get("link")
        kids.setdefault(p, []).append(c)
        children.add(c)
        if j.get("type") != "fixed":
            joints.append((j.get("name"), c))
    links = [l.get("name") for l in root.findall("link")]

    def below(link):
        out = {link}
        for c in kids.get(link, []):
            out |= below(c)
        return out

    expected = {name: below(child) for name, child in joints}
    roots = [l for l in links if l not in children]
    leaves = [l for l in links if l not in kids]
    return expected, (roots[0] if roots else None), leaves


EXPECTED_MOVED, ROOT_LINK, LEAF_LINKS = parse_urdf(args.urdf)

# A joint turned by ~30 deg rotates every downstream link by ~30 deg. Upstream links only
# wobble a degree or two (finite drive stiffness under gravity), so 10 deg separates them.
ROT_TOL_DEG = 10.0
REACH_TOL_DEG = 3.0

lines = []


def say(text=""):
    print(text)
    lines.append(text)


# ----- scene
SIM_DT = 1.0 / 120.0
sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=SIM_DT, device=args.device))
sim.set_camera_view([1.5, 1.5, 1.2], [0.0, 0.0, 0.2])
light = sim_utils.DomeLightCfg(intensity=2500.0, color=(0.8, 0.8, 0.8))
light.func("/World/Light", light)

robot = Articulation(
    ArticulationCfg(
        prim_path="/World/Taurus",
        spawn=sim_utils.UsdFileCfg(usd_path=args.usd),
        actuators={
            # stiffness/damping None -> keep the values stored in the USD
            "all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=None, damping=None),
        },
    )
)
sim.reset()

joint_names = list(robot.joint_names)
body_names = list(robot.body_names)
n_joints = len(joint_names)
say(f"Loaded {args.usd}")
say(f"{n_joints} joints, {len(body_names)} bodies")
say(f"joints: {joint_names}")
say(f"bodies: {body_names}")


def settle(n_steps):
    for _ in range(n_steps):
        robot.write_data_to_sim()
        sim.step()
        robot.update(SIM_DT)


def hold(target):
    robot.set_joint_position_target(target.unsqueeze(0))


def quat_angle_deg(q1, q2):
    """Angle between two batches of quaternions, in degrees."""
    dot = torch.sum(q1 * q2, dim=-1).abs().clamp(max=1.0)
    return torch.rad2deg(2.0 * torch.acos(dot))


if hasattr(robot.data, "soft_joint_pos_limits"):
    limits = robot.data.soft_joint_pos_limits[0].clone()
else:
    limits = robot.data.joint_pos_limits[0].clone()
dev = limits.device
zero = torch.zeros(n_joints, device=dev)

# ----- check 1 + 2: zero pose, scale, sag
hold(zero)
settle(int(1.0 / SIM_DT))
sag_deg = torch.rad2deg((robot.data.joint_pos[0] - zero).abs())
base_pos = robot.data.body_pos_w[0, body_names.index(ROOT_LINK)] if ROOT_LINK in body_names else None
say(f"\n=== Scale check (distance from {ROOT_LINK}, metres) ===")
for tip in LEAF_LINKS:
    if tip in body_names and base_pos is not None:
        d = torch.linalg.norm(robot.data.body_pos_w[0, body_names.index(tip)] - base_pos).item()
        say(f"  {tip:10s} {d:7.3f} m")
say("  (surgical arm reach should be a few tenths of a metre; thousands means mm treated as m)")

say("\n=== Sag check (zero pose held 1 s under gravity) ===")
worst = int(torch.argmax(sag_deg))
say(f"  max drift {sag_deg[worst].item():.2f} deg at {joint_names[worst]}")
say("  (near 0 is good; tens of degrees means the drive gains are too weak)")

# ----- check 3: per-joint moves
say("\n=== Per-joint test ===")
say(f"{'joint':8s} {'target':>7s} {'reached':>8s} {'err':>6s}  moved links  -> verdict")
results = []
for j, name in enumerate(joint_names):
    hold(zero)
    settle(args.steps)
    base_p = robot.data.body_pos_w[0].clone()
    base_q = robot.data.body_quat_w[0].clone()

    lo, hi = limits[j, 0].item(), limits[j, 1].item()
    target_rad = max(lo + 0.02, min(hi - 0.02, math.radians(args.target_deg)))
    tgt = zero.clone()
    tgt[j] = target_rad
    hold(tgt)
    settle(args.steps)

    reached = robot.data.joint_pos[0, j].item()
    err = math.degrees(abs(reached - target_rad))
    dq = quat_angle_deg(robot.data.body_quat_w[0], base_q)
    moved = {body_names[b] for b in range(len(body_names)) if dq[b] > ROT_TOL_DEG}
    others = (robot.data.joint_pos[0] - tgt).abs()
    others[j] = 0.0
    wobble = math.degrees(others.max().item())  # largest drift of the joints we did NOT command

    exp = EXPECTED_MOVED.get(name)
    if exp is None or not exp <= set(body_names):
        chain_ok = None
    else:
        chain_ok = (moved == exp)
    reach_ok = err <= REACH_TOL_DEG
    verdict = "PASS" if (reach_ok and chain_ok) else "CHECK"
    results.append((name, verdict))
    extra = ""
    if chain_ok is False:
        extra = f"  expected {sorted(exp)}; got {sorted(moved)}"
    elif chain_ok is None:
        extra = "  (link names differ from URDF; compare by eye)"
    say(f"{name:8s} {math.degrees(target_rad):7.1f} {math.degrees(reached):8.1f} {err:6.1f}  {len(moved):2d}"
        f"   wobble {wobble:4.1f} deg  -> {verdict}{extra}")

n_pass = sum(v == "PASS" for _, v in results)
say(f"\nSummary: {n_pass}/{n_joints} joints PASS")
if n_pass < n_joints:
    say("Needs a look: " + ", ".join(n for n, v in results if v == "CHECK"))

with open(args.report, "w") as f:
    f.write("\n".join(lines) + "\n")
print(f"\nReport saved to {args.report}")

# ----- GUI: keep the window open and gently wave every joint
if not getattr(args, "headless", False):
    print("GUI mode: waving joints. Close the window to quit.")
    t = 0.0
    phase = torch.linspace(0, 2 * math.pi, n_joints, device=dev)
    while simulation_app.is_running():
        tgt = 0.4 * torch.sin(0.6 * t + phase)
        tgt = torch.max(torch.min(tgt, limits[:, 1] - 0.02), limits[:, 0] + 0.02)
        hold(tgt)
        settle(1)
        t += SIM_DT

simulation_app.close()
