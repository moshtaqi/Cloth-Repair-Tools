"""Measure the nodes on the example shot, beside the usual ways of doing it.

    hython tests/compare.py

Simulates the shot first, about a minute. The numbers in the README come from
here. Nothing is read from the nodes' own reports.
"""

import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE), os.path.join(os.path.dirname(HERE), "examples")]

import hou  # noqa: E402

import build_example  # noqa: E402
from shapes import (crossings, inside, self_buried, self_crossings, sop, vex,  # noqa: E402
                    winding)


def crease(node):
    """Edges the cloth bends sharply over, by more than 60 degrees."""
    test = vex(node.parent(), node, """
        int n = 0;
        vector here = prim_normal(0, @primnum, .5, .5);
        foreach (int other; polyneighbours(0, @primnum))
            n += other > @primnum && dot(here, prim_normal(0, other, .5, .5)) < .5;
        i@sharp = n;""", "prim")
    total = sum(test.geometry().primIntAttribValues("sharp"))
    test.destroy()
    return total


def main():
    g = build_example.build_scene()
    n = g.node
    for frame in range(1, build_example.LAST + 1):
        hou.setFrame(frame)
        n("solver").cook()
    body = n("posed")

    print("\nCOLLIDER  points buried in another part")
    sdf = sop(g, "clothrepair::repair_collider", body, detect="sdf", gap=0.8)
    print("  as posed                        %5d" % self_buried(body))
    print("  Repair Collider, from an SDF    %5d" % self_buried(sdf))
    print("  Repair Collider                 %5d" % self_buried(n("repair_collider")))

    print("\nPANTS ON BODY                     inside  crossing  sharp edges  self-crossings")
    pants = n("BEFORE_pants")
    # The common fix: send every buried point to the nearest skin.
    marked = vex(g, sop(g, "windingnumber", pants, body, attrib="wn"), "i@group_in = f@wn > .5;")
    ray = sop(g, "ray", marked, body, group="in", method="minimum", lift=0.001)
    # And the field version of it: out along a signed distance field.
    field = sop(g, "vdbfrompolygons", body, voxelsize=0.002, interiorbandvoxels=24)
    vdb = vex(g, pants, """
        for (int i = 0; i < 3; i++) {
            float d = volumesample(1, 0, @P);
            if (d < .001) @P += normalize(volumegradient(1, 0, @P)) * (.001 - d);
        }""", "point", field)
    for label, node in (("as deformed", pants), ("Ray SOP, nearest point", ray),
                        ("VDB, out along the gradient", vdb), ("Repair Cloth on Body", n("repair_pants_on_body"))):
        print("  %-30s  %5d  %8d  %11d  %14d" % (label, inside(node, body), crossings(node, body), crease(node), self_crossings(node)))

    print("\nTANK TOP OVER PANTS               edges crossing  self-crossings")
    for label, a, b in (("as deformed", pants, n("BEFORE_tanktop")),
                        ("after all four nodes", n("AFTER_pants"), n("AFTER_tanktop"))):
        print("  %-30s  %13d  %14d" % (label, crossings(a, b), self_crossings(b)))
    print("  tank top points inside the body %d -> %d" % (inside(n("add_cloth_folds"), body), inside(n("AFTER_tanktop"), body)))

    print("\nTIME on one frame")
    for name, parm in (("repair_collider", "gap"), ("add_cloth_folds", "height"),
                       ("repair_tanktop_on_body", "clearance"), ("repair_cloth_layers", "gap")):
        node = n(name)
        node.geometry()
        node.parm(parm).set(node.parm(parm).eval() * 1.01)      # so that it has to work again
        start = time.time()
        points = len(node.geometry().iterPoints())
        print("  %-24s %6d points  %.1f s" % (name, points, time.time() - start))


if __name__ == "__main__":
    main()
