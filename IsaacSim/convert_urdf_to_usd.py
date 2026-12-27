"""Convert the cleaned Taurus URDF to USD with Isaac Lab, then list its joints.

Run it inside the Isaac container with /isaac-sim/python.sh (see run_convert.sh).

    /isaac-sim/python.sh convert_urdf_to_usd.py --headless \
        --urdf /workspace/taurus/Taurus_USD/taurus.urdf \
        --usd_dir /workspace/taurus/Taurus_USD/usd

Step 1 converts the URDF. Step 2 reopens the USD and prints every joint (prim
path, limits, drive gains) so you can copy the paths into the keybinding config.

NOTE: written against Isaac Lab 2.3 (container isaac-lab_2.3.2). If a config
field name is rejected, the error message names it; send it to me.
"""
import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--urdf", required=True, help="cleaned taurus.urdf")
parser.add_argument("--usd_dir", required=True, help="folder for the USD output")
parser.add_argument("--usd_name", default="taurus.usd")
parser.add_argument("--stiffness", type=float, default=200.0, help="placeholder PD gain")
parser.add_argument("--damping", type=float, default=20.0, help="placeholder PD gain")
AppLauncher.add_app_launcher_args(parser)  # adds --headless etc.
args = parser.parse_args()

# The app must start before any other isaac / omni / pxr import.
simulation_app = AppLauncher(args).app

from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg  # noqa: E402
from pxr import Usd, UsdPhysics  # noqa: E402

# ---------------------------------------------------------------- step 1
cfg = UrdfConverterCfg(
    asset_path=args.urdf,
    usd_dir=args.usd_dir,
    usd_file_name=args.usd_name,
    force_usd_conversion=True,   # rebuild even if a USD already exists
    fix_base=True,               # bolt the base to the world
    merge_fixed_joints=False,    # keep every link so nothing disappears
    make_instanceable=False,
    joint_drive=UrdfConverterCfg.JointDriveCfg(
        gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(
            stiffness=args.stiffness, damping=args.damping
        ),
    ),
)
converter = UrdfConverter(cfg)
usd_path = converter.usd_path
print("\n=== USD written to:", usd_path, "===\n")

# ---------------------------------------------------------------- step 2
stage = Usd.Stage.Open(usd_path)
print("Default prim:", stage.GetDefaultPrim().GetPath() if stage.GetDefaultPrim() else None)
print(f"{'joint prim path':70s} {'lower':>8s} {'upper':>8s}  stiff   damp")
count = 0
for prim in stage.Traverse():
    if not prim.IsA(UsdPhysics.RevoluteJoint):
        continue
    joint = UsdPhysics.RevoluteJoint(prim)
    lo = joint.GetLowerLimitAttr().Get()
    hi = joint.GetUpperLimitAttr().Get()
    drive = UsdPhysics.DriveAPI.Get(prim, "angular")
    k = drive.GetStiffnessAttr().Get() if drive else None
    d = drive.GetDampingAttr().Get() if drive else None
    print(f"{str(prim.GetPath()):70s} {lo:8.1f} {hi:8.1f}  {k}  {d}")
    count += 1
import xml.etree.ElementTree as _ET
_exp = sum(1 for j in _ET.parse(args.urdf).getroot().findall("joint") if j.get("type") != "fixed")
print(f"\n{count} revolute joints in USD (limits are in DEGREES). URDF has {_exp} non-fixed joints."
      + ("" if count == _exp else "  <-- MISMATCH, check the URDF joint types"))

simulation_app.close()
