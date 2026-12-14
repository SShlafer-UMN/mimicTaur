# Taurus_USD_v8

Same robot as `Taurus_USD_v7` (built from `Attempt_7/taurus.urdf`), with two
collision changes. It was edited from v7 directly, not re-run through the
URDF converter, so there is no `config.yaml` or joint check report here.

## What changed from v7

Only `usd/configuration/taurus_physics.usd` differs. The other four `.usd`
files are byte-identical to v7.

| Setting | v7 | v8 |
|---|---|---|
| Self-collision (`physxArticulation:enabledSelfCollisions` on `/taurus/root_joint`) | off | on |
| Collider shape on all 16 links (`physics:approximation`) | `convexHull` | `convexDecomposition` |
| Decomposition settings (`physxConvexDecompositionCollision:*`) | n/a | `maxConvexHulls` 64, `errorPercentage` 2, `shrinkWrap` true; others at PhysX defaults |

No link pairs are filtered out of collision.

### Overlap at the zero pose (shoulder vs elbow, not directly jointed)

Estimated offline with V-HACD, the same decomposition algorithm PhysX uses.
PhysX's own result may differ slightly.

| Collider | Left | Right |
|---|---|---|
| v7: one convex hull per link | 20 mm overlap | 20 mm overlap |
| PhysX default decomposition (32 pieces, 10%, no shrink wrap) | 1.8 mm | 3.0 mm |
| v8 settings | 0.0 mm | 0.4 mm |

The real parts are about 11 mm apart. No other non-jointed pair overlaps.
The right shoulder mesh is not a closed solid (the left is), which probably
explains the leftover 0.4 mm on the right.

## Why

With v7's single convex hull per link, the shoulder and elbow colliders on
each side overlap by about 20 mm at the zero pose, even though the real
parts are about 11 mm apart. The hull covers over the opening in the
shoulder that the elbow sits in. With self-collision on, PhysX would treat
that overlap as a collision and push the arms apart at Play. Convex
decomposition splits each part into several convex pieces that follow its
hollows, so self-collision can stay on without ignoring any pair.

## To get the same result from the pipeline

In the converter's `config.yaml`, set:

```yaml
collider_type: convex_decomposition
self_collision: true
```

If the converter leaves the decomposition settings at PhysX's defaults, the
2-3 mm overlap above remains. Either set the three decomposition values
afterwards, or skip the config change and run `make_v8_colliders.py` (in this
folder) on the converter's `taurus_physics.usd`. The script makes both changes.

## Status

Not yet verified in Isaac Sim. The first Play takes longer than v7 while
PhysX computes the decompositions. Open `usd/taurus.usd` as usual; the robot
is still at `/taurus`.
