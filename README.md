# Cloth Repair

Four Houdini nodes that fix simulated cloth without simulating it again.

![Tank top and pants before and after. Red marks cloth that passes through the body or another garment.](docs/faults.png)

*Red marks cloth that passes through the body or through another garment. One Vellum
simulation, before and after the nodes.*

Cloth rarely comes out of a solver finished. The body's own arm sinks into its chest and
traps the cloth between. Skin shows through a waistband. A shirt and the pants under it
swap places. A coarse simulation is squeezed at the elbow and has too few points to
wrinkle. Simulating again takes time and tends to move the problem. These nodes fix the
result instead, in a second or two a frame.

| Node | What it does | Where it goes |
| --- | --- | --- |
| **Repair Collider** | Pulls apart body parts that pass through each other | Before the solver |
| **Add Cloth Folds** | Adds folds where the cloth is squeezed | After the solver |
| **Repair Cloth on Body** | Moves cloth back out of the body | After the folds |
| **Repair Cloth Layers** | Puts each garment back outside the one under it | Last |

## Measured

On the example shot, frame 48. Nothing here is read from the nodes' own reports:
[`tests/compare.py`](tests/compare.py) simulates the shot and checks the results its own way.

| Pants on the body | Points inside | Edges crossing | Sharp creases | Crossing themselves |
| --- | ---: | ---: | ---: | ---: |
| As deformed | 337 | 240 | 32 | 0 |
| Ray SOP, to the nearest point | 0 | 21 | 124 | 21 |
| Pushed out along a VDB distance field | 343 | 236 | 35 | 0 |
| **Repair Cloth on Body** | **0** | **0** | **32** | **0** |

The distance field fails here because this body has open eye sockets and an open mouth, so
the field cannot tell inside from outside.

| Whole shot | Before | After |
| --- | ---: | ---: |
| Body points buried in another body part | 280 | 0 |
| Tank top points inside the body, folds added | 347 | 0 |
| Edges where the tank top and pants cross | 210 | 0 |

## The nodes

### Repair Collider

![A slice through the armpit: arm and chest overlap before, and stand apart after.](docs/collider.png)

Finds buried points by winding number. A distance field measures to the nearest polygon,
and for a point buried in another part, that polygon is its own. On this shot,
finding them with a field left all 280 in place. Each side of an overlap then backs off half the distance, plus half
the gap you ask for. If a push would fold the surface through itself, it is taken back.

### Repair Cloth on Body

Moves cloth out along the shortest way to open skin. It spreads each push into the cloth
around it, so there is no crease, and checks the middle of every polygon as well as its
corners. The two walls of a hem move together, so one is not pushed through the other.

### Repair Cloth Layers

![A hem that sank into the waistband hangs over it after the repair.](docs/hem.png)

Takes up to four garments, from the inside out. Only the garment that belongs on top moves,
and only outward. A painted mask marks where a shirt is tucked in. If the paint stops short
of the waistband, the node carries it the rest of the way.

### Add Cloth Folds

![A smooth sleeve on a bent elbow gains folds on the inside of the bend.](docs/folds.png)

Compares each frame with the cloth at rest, finds where and in which direction it has been
squeezed, and raises folds across that direction. The folds are as deep as the lost length
needs: in the tests they give back 101% of it. The pattern is laid out on the rest shape, so
it stays on the same threads as the cloth moves.

## Install

Needs Houdini 22. Built and tested on 22.0.368, Windows.

```
hython build.py
```

This builds the four HDAs into `otls/`. Copy them to the `otls` folder in your Houdini
preferences, or add the folder to `HOUDINI_OTLSCAN_PATH`. The nodes are under
**Cloth Repair** in the Tab menu.

The HDAs are built from Python source, so a change to a node is a readable diff.

## Try it

```
hython examples/build_example.py
```

This writes `examples/cloth_repair_example.hip`: the shot above and the bent elbow, with
`BEFORE` and `AFTER` nulls to flip between. The character is the Tommy test geometry that
ships with Houdini. Play it from frame 1 so the simulation runs.

Every distance is in centimetres, whether the scene is in centimetres or metres. Each node
leaves its counts in detail attributes, so a farm job can check a shot without anyone
opening it.

## Tests

```
hython tests/test_nodes.py
```

41 tests on plain shapes, in about 30 seconds. They grade the geometry with their own
measurements rather than the nodes' reports.

## Limits

- **A hand buried deep in a hip is only partly separated.** With the arms dropped until the
  hands sink into the hips, 51 of 1,927 buried points were left and some of the surface
  folded. Fix a pose like that in animation.
- **Cloth between two body parts that overlap has nowhere to go.** Some stays buried, and the
  node warns.
- **The result is cosmetic.** Repaired cloth no longer obeys the solver, so do this last.
- **Each frame is repaired on its own.** Repair Cloth on Body can update velocity for motion
  blur. The other nodes leave `v` as it came in.
- **Cloth modelled with thickness all over is treated as one long hem.** Add folds before
  you thicken it.
