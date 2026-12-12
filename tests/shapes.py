"""Neutral test geometry and independent measurements.

Nothing here reads a node's own report. Each result is graded by a different
method from the one the node uses to make it.
"""
import math

import hou


def sop(parent, kind, *inputs, **parms):
    node = parent.createNode(kind)
    for i, source in enumerate(inputs):
        if source is not None:
            if isinstance(source, tuple):
                node.setInput(i, source[0], source[1])
            else:
                node.setInput(i, source)
    for name, value in parms.items():
        if name == "class_":
            name = "class"
        (node.parmTuple(name) if isinstance(value, tuple) else node.parm(name)).set(value)
    return node


def vex(parent, source, code, run="point", *others):
    return sop(parent, "attribwrangle", source, *others,
               class_={"detail": 0, "prim": 1, "point": 2}[run], snippet=code)


def capsule(parent, radius=10.0, height=60.0, rows=60, cols=64):
    """A closed limb: a sphere pulled long, with even enough quads."""
    ball = sop(parent, "sphere", type="polymesh", rad=(radius,) * 3, rows=rows, cols=cols)
    return vex(parent, ball, "@P.y += sign(@P.y) * smooth(0, %f, abs(@P.y)) * %f;" % (radius * 0.5, height / 2 - radius))


def place(parent, source, t=(0, 0, 0), r=(0, 0, 0), s=1.0):
    return sop(parent, "xform", source, t=t, r=r, scale=s)


def named(parent, source, path):
    return vex(parent, source, 's@path = "%s";' % path, "prim")


def tube(parent, radius, y0, y1, rows=90, cols=160):
    """An open sleeve of cloth around the Y axis."""
    grid = sop(parent, "tube", type="polymesh" if False else "poly", rad=(radius, radius), height=y1 - y0, rows=rows, cols=cols, cap=0)
    return place(parent, grid, t=(0, (y0 + y1) / 2, 0))


# --- measurements ------------------------------------------------------------

def winding(points_of, mesh):
    """Winding number of every point against a closed mesh."""
    g = points_of.parent()
    node = sop(g, "windingnumber", points_of, mesh, attrib="grade_wn")
    values = node.geometry().pointFloatAttribValues("grade_wn")
    node.destroy()
    return values


def self_buried(node):
    """Surface points inside another part of the same mesh. 0.5 is the surface."""
    return sum(1 for w in winding(node, node) if w > 1.05)


def inside(cloth, body):
    return sum(1 for w in winding(cloth, body) if w > 0.5)


def folded(node):
    return sum(1 for w in winding(node, node) if w < -0.25)


def positions(node, output=0):
    return node.geometry(output).pointFloatAttribValues("P")


def moves(a, b):
    out = []
    for i in range(0, len(a), 3):
        out.append(math.sqrt(sum((a[i + k] - b[i + k]) ** 2 for k in range(3))))
    return out


def crossings(a, b):
    """Edges of either mesh that pass through the other, by ray."""
    g = a.parent()
    code = """
int n = 0;
foreach (int q; neighbours(0, @ptnum)) {
    if (q < @ptnum) continue;
    vector p1 = point(0, "P", q), hit, uv;
    n += intersect(1, @P, p1 - @P, hit, uv) >= 0;
}
i@cross = n;
"""
    total = 0
    for first, second in ((a, b), (b, a)):
        node = vex(g, first, code, "point", second)
        total += sum(node.geometry().pointIntAttribValues("cross"))
        node.destroy()
    return total


def self_crossings(node):
    """Edges that pass through the same garment somewhere else."""
    code = """
int n = 0;
foreach (int q; neighbours(0, @ptnum)) {
    if (q < @ptnum) continue;
    vector d = vector(point(0, "P", q)) - @P, hits[], uvs[];
    int prims[];
    intersect_all(0, @P, d, hits, prims, uvs, 1e-5, -1);
    foreach (int prim; prims) {
        if (prim < 0) continue;
        int pts[] = primpoints(0, prim);
        if (find(pts, @ptnum) < 0 && find(pts, q) < 0) { n++; break; }
    }
}
i@cross = n;
"""
    test = vex(node.parent(), node, code)
    total = sum(test.geometry().pointIntAttribValues("cross"))
    test.destroy()
    return total


def attribs(node, output=0):
    geo = node.geometry(output)
    return {"point": sorted(a.name() for a in geo.pointAttribs()),
            "vertex": sorted(a.name() for a in geo.vertexAttribs()),
            "prim": sorted(a.name() for a in geo.primAttribs()),
            "detail": sorted(a.name() for a in geo.globalAttribs())}
