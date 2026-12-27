"""Show the export exactly as the URDF describes it (no Corke toolbox involved).

    python view_export.py "path\\to\\export folder"
    python view_export.py "path\\to\\export folder" --q qL2=30 qR4=-45     (angles in degrees)

Opens an interactive 3D view in your browser and saves it, plus a PNG, in results/.
"""
import argparse
import webbrowser
import xml.etree.ElementTree as ET

import matplotlib
import numpy as np
import trimesh

from taurus_urdf import RESULTS, exact_fk, find_urdf, load_meshes, placed

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

COLOURS = {"L": (0.12, 0.47, 0.71), "R": (0.84, 0.15, 0.16)}
GREY = (0.6, 0.6, 0.6)

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("export", help="export folder, or the .urdf file")
ap.add_argument("--q", nargs="*", default=[], help="joint angles in degrees, e.g. qL2=30")
ap.add_argument("--no-browser", action="store_true")
args = ap.parse_args()

urdf = find_urdf(args.export)
root = ET.parse(urdf).getroot()
angles = {k: np.radians(float(v)) for k, v in (s.split("=") for s in args.q)}
unknown = set(angles) - {j.get("name") for j in root.findall("joint")}
if unknown:
    raise SystemExit(f"Unknown joint names: {sorted(unknown)}")

world = exact_fk(root, angles)
meshes = load_meshes(root, urdf)
name = root.get("name", "robot").replace(" ", "_")

print(f"{'link':12s} {'x':>8s} {'y':>8s} {'z':>8s}")
for link, T in world.items():
    print(f"{link:12s} {T[0, 3]:8.4f} {T[1, 3]:8.4f} {T[2, 3]:8.4f}")

scene = trimesh.Scene()
for link, m in meshes.items():
    part = m.copy()
    part.apply_transform(world[link])
    part.visual.face_colors = [int(c * 255) for c in COLOURS.get(link[0], GREY)] + [255]
    scene.add_geometry(part, node_name=link)
scene.add_geometry(trimesh.creation.axis(origin_size=0.008, axis_length=0.15), node_name="base_axes")

from trimesh.viewer.notebook import scene_to_html  # noqa: E402
html = RESULTS / f"{name}_view.html"
html.write_text(scene_to_html(scene), encoding="utf-8")

pts = {link: placed(m, world[link]) for link, m in meshes.items()}
allv = np.vstack(list(pts.values()))
c, r = (allv.max(0) + allv.min(0)) / 2, (allv.max(0) - allv.min(0)).max() / 2 * 1.05
fig = plt.figure(figsize=(15, 5.5))
for k, (elev, azim, title) in enumerate([(20, -60, "3D"), (90, -90, "top"), (0, -90, "front")]):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d")
    for link, v in pts.items():
        ax.add_collection3d(Poly3DCollection(v[meshes[link].faces], facecolor=COLOURS.get(link[0], GREY),
                                             alpha=0.35, edgecolor="none"))
    for i in range(3):
        getattr(ax, f"set_{'xyz'[i]}lim")(c[i] - r, c[i] + r)
    ax.set_box_aspect([1, 1, 1])
    ax.view_init(elev, azim)
    ax.set_title(title)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
pose = "zero pose" if not angles else ", ".join(args.q)
fig.suptitle(f"{root.get('name')} - {pose}   (blue = left arm, red = right arm)")
fig.tight_layout()
png = RESULTS / f"{name}_view.png"
fig.savefig(png, dpi=120)

print(f"\nSaved {html}\nSaved {png}")
if not args.no_browser:
    webbrowser.open(html.as_uri())
