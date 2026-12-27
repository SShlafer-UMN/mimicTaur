"""Shared helpers for the Taurus URDF check kit."""
from __future__ import annotations

import atexit
import os
import re
import shutil
import sys
import tempfile
import warnings
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore", category=DeprecationWarning)

KIT_DIR = Path(__file__).resolve().parent
RESULTS = KIT_DIR / "results"
RESULTS.mkdir(exist_ok=True)


# ---------- finding the export ----------

def find_urdf(path: str) -> Path:
    """Accept either the export folder or the .urdf file itself."""
    p = Path(path).expanduser().resolve()
    if p.is_file() and p.suffix.lower() == ".urdf":
        return p
    if p.is_dir():
        found = sorted(p.rglob("*.urdf"))
        if len(found) == 1:
            return found[0]
        if not found:
            sys.exit(f"No .urdf file inside {p}")
        sys.exit("More than one .urdf in that folder, give the file itself:\n  " + "\n  ".join(map(str, found)))
    sys.exit(f"Not found: {p}")


def package_names(urdf: Path) -> list[str]:
    return sorted(set(re.findall(r"package://([^/]+)/", urdf.read_text(encoding="utf-8"))))


def package_root(urdf: Path) -> Path:
    """The export folder (the one holding urdf/ and meshes/)."""
    return urdf.parent.parent


def mesh_path(filename: str, urdf: Path) -> Path:
    if filename.startswith("package://"):
        rel = re.match(r"package://[^/]+/(.*)", filename).group(1)
        return package_root(urdf) / rel
    if filename.startswith("file://"):
        return Path(filename[7:])
    return urdf.parent / filename


# ---------- reading the URDF directly (no toolbox) ----------

def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def origin_matrix(el) -> np.ndarray:
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
        T[:3, :3] = rpy_matrix(*[float(v) for v in o.get("rpy", "0 0 0").split()])
    return T


def axis_rotation(axis, angle) -> np.ndarray:
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K
    return T


def joint_axis(joint) -> np.ndarray:
    ax = joint.find("axis")
    return np.array([float(v) for v in ax.get("xyz").split()]) if ax is not None else np.array([1.0, 0, 0])


def exact_fk(root, angles: dict | None = None) -> dict[str, np.ndarray]:
    """Pose of every link, computed straight from the URDF: parent * origin * rotation(axis, q)."""
    angles = angles or {}
    joints = root.findall("joint")
    children = {j.find("child").get("link") for j in joints}
    base = next(l.get("name") for l in root.findall("link") if l.get("name") not in children)
    world, pending = {base: np.eye(4)}, list(joints)
    while pending:
        progress = False
        for j in list(pending):
            parent, child = j.find("parent").get("link"), j.find("child").get("link")
            if parent not in world:
                continue
            T = world[parent] @ origin_matrix(j)
            if j.get("type") in ("revolute", "continuous") and j.get("name") in angles:
                T = T @ axis_rotation(joint_axis(j), angles[j.get("name")])
            world[child] = T
            pending.remove(j)
            progress = True
        if not progress:
            sys.exit("The URDF has joints whose parent link is never reached from the base.")
    return world


def load_meshes(root, urdf: Path) -> dict:
    """Visual mesh of each link (trimesh), in the link's own frame."""
    import trimesh
    meshes = {}
    for link in root.findall("link"):
        m_el = link.find("visual/geometry/mesh")
        if m_el is None:
            continue
        path = mesh_path(m_el.get("filename"), urdf)
        if path.exists():
            m = trimesh.load(path, force="mesh")
            if len(m.faces) == 0:
                continue
            m.apply_transform(origin_matrix(link.find("visual")))
            meshes[link.get("name")] = m
    return meshes


def placed(mesh, T) -> np.ndarray:
    return (T @ np.c_[mesh.vertices, np.ones(len(mesh.vertices))].T).T[:, :3]


# ---------- loading into the Corke Robotics Toolbox ----------

def load_corke(urdf: Path):
    """Load the URDF into roboticstoolbox.

    The toolbox refuses package names with spaces. If the export has one, a renamed copy
    is made in a temporary folder (the export itself is not touched).
    """
    import roboticstoolbox as rtb

    names = package_names(urdf)
    if any(" " in n for n in names):
        tmp = Path(tempfile.mkdtemp(prefix="taurus_check_"))
        atexit.register(shutil.rmtree, tmp, ignore_errors=True)
        copy = tmp / "taurus_export"
        shutil.copytree(package_root(urdf), copy, ignore=shutil.ignore_patterns("*.log"))
        text = urdf.read_text(encoding="utf-8")
        for n in names:
            text = text.replace(f"package://{n}/", "package://taurus_export/")
        load_path = copy / "urdf" / "taurus_export.urdf"
        load_path.write_text(text, encoding="utf-8")
        pkg = copy / "package.xml"
        if pkg.exists():
            pkg.write_text(re.sub(r"<name>.*?</name>", "<name>taurus_export</name>",
                                  pkg.read_text(encoding="utf-8"), count=1), encoding="utf-8")
    else:
        load_path = urdf

    try:
        from roboticstoolbox.models.URDF.URDFRobot import URDF_file
        elinks, name, _ = URDF_file(str(load_path))
        robot = rtb.Robot(elinks, name=name)
    except ImportError:
        robot = rtb.Robot.URDF(str(load_path))
    robot.urdf_path = urdf
    return robot


def joint_names(robot) -> list[str]:
    """URDF joint names in the order of robot.q."""
    root = ET.parse(robot.urdf_path).getroot()
    by_child = {j.find("child").get("link"): j.get("name") for j in root.iter("joint")
                if j.get("type") in ("revolute", "continuous", "prismatic")}
    names = [None] * robot.n
    for link in robot.links:
        if link.isjoint:
            names[link.jindex] = by_child.get(link.name, f"q{link.jindex}")
    return names


def arm_ends(robot) -> list[str]:
    """The two gripper links (chain ends whose names start with L_ or R_)."""
    ends = [l.name for l in robot.ee_links]
    arms = [e for e in ends if e[:2] in ("L_", "R_")]
    return arms or ends


def home_pose(robot) -> np.ndarray:
    q = np.zeros(robot.n)
    return np.clip(q, robot.qlim[0], robot.qlim[1]) if robot.qlim is not None else q


def side_of(joint_name: str) -> str | None:
    """'left', 'right' or None, from names like qL3, q1R, L_elbow or left_j2."""
    n = joint_name.upper()
    if n.startswith(("QL", "L_", "LEFT")) or (n.startswith("Q") and n.endswith("L")):
        return "left"
    if n.startswith(("QR", "R_", "RIGHT")) or (n.startswith("Q") and n.endswith("R")):
        return "right"
    return None


def open_swift(robot):
    import spatialgeometry as sg
    import swift
    from spatialmath import SE3

    env = swift.Swift()
    env.launch(realtime=True, headless=bool(os.environ.get("TAURUS_HEADLESS")) or None)
    env.add(robot)
    env.add(sg.Cuboid([1.2, 1.2, 0.01], pose=SE3(0, 0, -0.005), color=[0.85, 0.85, 0.85, 1.0]))
    env.set_camera_pose([1.0, -1.0, 0.8], [0.15, 0.0, 0.2])
    return env
