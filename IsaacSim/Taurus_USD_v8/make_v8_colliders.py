"""
Apply the v8 collision changes to a converter-made Taurus USD.

Usage (any Python with USD, e.g. Isaac Sim's ./python.sh, or pip install usd-core):
    python make_v8_colliders.py path/to/usd/configuration/taurus_physics.usd

Edits that file in place:
  * self-collision on  (physxArticulation:enabledSelfCollisions on /taurus/root_joint)
  * every collider under /colliders -> convexDecomposition with
    maxConvexHulls 64, errorPercentage 2, shrinkWrap true
Run it on a copy if you want to keep the original.
"""

import sys

from pxr import Sdf

API = "PhysxConvexDecompositionCollisionAPI"
SETTINGS = {
    "physxConvexDecompositionCollision:maxConvexHulls": (Sdf.ValueTypeNames.Int, 64),
    "physxConvexDecompositionCollision:errorPercentage": (Sdf.ValueTypeNames.Float, 2.0),
    "physxConvexDecompositionCollision:shrinkWrap": (Sdf.ValueTypeNames.Bool, True),
}


def main(path):
    layer = Sdf.Layer.FindOrOpen(path)
    if layer is None:
        sys.exit(f"Can't open {path}")

    sc = layer.GetAttributeAtPath("/taurus/root_joint.physxArticulation:enabledSelfCollisions")
    if sc is None:
        sys.exit("No /taurus/root_joint.physxArticulation:enabledSelfCollisions in this layer")
    sc.default = True

    changed = []

    def visit(spec):
        approx = spec.attributes.get("physics:approximation")
        if approx is not None:
            approx.default = "convexDecomposition"
            ops = spec.GetInfo("apiSchemas")
            items = list(ops.prependedItems)
            if API not in items:
                ops.prependedItems = items + [API]
                spec.SetInfo("apiSchemas", ops)
            for name, (vtype, value) in SETTINGS.items():
                attr = spec.attributes.get(name) or Sdf.AttributeSpec(
                    spec, name, vtype, Sdf.VariabilityUniform)
                attr.default = value
            changed.append(spec.path.pathString)
        for child in spec.nameChildren:
            visit(child)

    root = layer.GetPrimAtPath("/colliders")
    if root is None:
        sys.exit("No /colliders scope in this layer")
    visit(root)
    layer.Save()
    print(f"self-collision on; {len(changed)} colliders -> convexDecomposition")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
