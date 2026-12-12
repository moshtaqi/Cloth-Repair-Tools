"""Build the example shot.

    hython examples/build_example.py [scene.hip]

Everything in it ships with Houdini: the character is the Tommy test geometry.
He twists and drops his arms. A coarse copy of the tank top is simulated with
Vellum and the detailed garments are deformed onto it, which is how a lot of
production cloth is made -- and what lets skin and waistbands through.

BEFORE is that result as it comes. AFTER runs it through the four nodes.

A second object, elbow_example, is a sleeve on a bending arm. The cloth on the
inside of the bend has nowhere to go, which is what Add Cloth Folds looks for.
"""

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import hou  # noqa: E402

import build  # noqa: E402

LAST = 48

POSE = """
// A simple two-joint pose: the arms come down, the chest twists and leans.
// Garments take the same pose from the body through a point deform.
float t = smooth(1, %(last)d * .75, @Frame);
for (int side = -1; side <= 1; side += 2) {
    vector shoulder = set(side * .165, 1.44, -.02);
    // How far from the hand, along the skin: short down the arm, long on the
    // chest, so the two part at the shoulder and armpit.
    float w = (1 - smooth(.44, .62, f@from_hand)) * smooth(.08, .12, side * @P.x);
    matrix3 arm = ident();
    rotate(arm, radians(-side * chf("drop")) * t * w, {0, 0, 1});
    @P = (@P - shoulder) * arm + shoulder;
}
float up = smooth(.95, 1.45, @P.y);
matrix3 chest = ident();
rotate(chest, radians(chf("lean")) * t * up, {0, 0, 1});
rotate(chest, radians(chf("twist")) * t * up, {0, 1, 0});
vector hips = {0, 1.0, 0};
@P = (@P - hips) * chest + hips;
"""


BEND = """
// Bend a straight limb round an elbow. Everything on it keeps its distance from
// the bone, so the inside of the bend is squeezed and the outside stretched.
float angle = radians(chf("bend")) * smooth(1, %(last)d * .75, @Frame);
if (angle > 1e-4) {
    float soft = .16, radius = soft / angle;
    float turn = clamp(@P.y / soft + .5, 0, 1) * angle;
    vector dir = set(sin(turn), cos(turn), 0), side = set(cos(turn), -sin(turn), 0);
    float past = @P.y > soft * .5 ? @P.y - soft * .5 : min(@P.y + soft * .5, 0);
    @P = set(radius * (1 - cos(turn)), radius * sin(turn), @P.z) + dir * past + side * @P.x;
}
"""


def add(parent, kind, name, *inputs, **parms):
    node = parent.createNode(kind, name)
    for index, source in enumerate(inputs):
        if source is not None:
            node.setInput(index, *(source if isinstance(source, tuple) else (source,)))
    for key, value in parms.items():
        (node.parmTuple(key) if isinstance(value, tuple) else node.parm(key)).set(value)
    return node


def build_scene():
    for path in build.build_all(os.path.join(ROOT, "otls")):
        hou.hda.installFile(path)
    hou.playbar.setFrameRange(1, LAST) if hou.isUIAvailable() else hou.hscript("tset `1/$FPS` `%d/$FPS`" % LAST)
    hou.setFrame(1)
    geo = hou.node("/obj").createNode("geo", "cloth_repair_example")

    tommy = add(geo, "testgeometry_tommy", "tommy")
    parts = {}
    for name in ("body", "tanktop", "pants"):
        picked = add(geo, "blast", "pick_%s" % name, tommy, group=name, negate=1)
        parts[name] = add(geo, "attribdelete", name, picked, ptdel="*", vtxdel="*",
                          primdel="*", dtldel="*")

    # --- the animation -------------------------------------------------------
    hands = add(geo, "attribwrangle", "hands", parts["body"], snippet="i@group_hands = abs(@P.x) > .49;")
    weights = add(geo, "distancealonggeometry", "from_hand", hands, startpts="hands", outattrib="from_hand")
    body = add(geo, "attribwrangle", "pose", weights, snippet=POSE % {"last": LAST})
    body = add(geo, "attribdelete", "posed", body, ptdel="from_hand")
    group = body.inputs()[0].parmTemplateGroup()
    for name, value in (("drop", 12), ("lean", -7), ("twist", 24)):
        group.append(hou.FloatParmTemplate(name, name.title() + " (degrees)", 1, (value,)))
    body.inputs()[0].setParmTemplateGroup(group)

    # --- 1: the collider ------------------------------------------------------
    collider = add(geo, "clothrepair::repair_collider", "repair_collider", body, gap=0.8)

    # --- the simulation, on a coarse copy of the tank top ---------------------
    proxy = add(geo, "remesh", "proxy_tanktop", parts["tanktop"], targetsize=0.022, iterations=3)
    cloth = add(geo, "vellumconstraints", "cloth", proxy, constrainttype="cloth")
    # The pants hold the hem in life; here the straps and the friction do.
    solver = add(geo, "vellumsolver", "solver", (cloth, 0), (cloth, 1), collider, substeps=4)
    simmed = add(geo, "filecache", "sim_cache", solver)
    tank = add(geo, "pointdeform", "deform_tanktop", parts["tanktop"], proxy, simmed)
    pants = add(geo, "pointdeform", "deform_pants", parts["pants"], parts["body"], body)

    before = add(geo, "null", "BEFORE_tanktop", tank), add(geo, "null", "BEFORE_pants", pants)

    # --- 2 to 4: the repairs --------------------------------------------------
    finer = add(geo, "subdivide", "finer_cloth", tank, iterations=1)
    folds = add(geo, "clothrepair::add_cloth_folds", "add_cloth_folds", finer)
    on_body = add(geo, "clothrepair::repair_cloth_on_body", "repair_tanktop_on_body", folds, body)
    on_body_pants = add(geo, "clothrepair::repair_cloth_on_body", "repair_pants_on_body", pants, body)
    layers = add(geo, "clothrepair::repair_cloth_layers", "repair_cloth_layers", body, on_body_pants, on_body)
    after = add(geo, "null", "AFTER_pants", (layers, 0)), add(geo, "null", "AFTER_tanktop", (layers, 1))

    result = add(geo, "merge", "RESULT", body, *after)
    result.setDisplayFlag(True)
    result.setRenderFlag(True)
    geo.layoutChildren()
    return geo


def build_elbow():
    geo = hou.node("/obj").createNode("geo", "elbow_example")

    def bent(name, source):
        node = add(geo, "attribwrangle", name, source, snippet=BEND % {"last": LAST})
        group = node.parmTemplateGroup()
        group.append(hou.FloatParmTemplate("bend", "Bend (degrees)", 1, (85.0,)))
        node.setParmTemplateGroup(group)
        return node

    limb = add(geo, "tube", "limb", type="poly", rad=(.042, .046), height=.6, rows=90, cols=48, cap=1)
    arm = bent("arm", limb)
    # As coarse as a simulation proxy: too few points to fold by itself.
    sleeve = add(geo, "tube", "sleeve", type="poly", rad=(.056, .059), height=.36, rows=14, cols=20, cap=0)
    sleeve = bent("sleeve_bent", sleeve)
    finer = add(geo, "subdivide", "finer_sleeve", sleeve, iterations=4)
    add(geo, "null", "BEFORE", finer)
    folds = add(geo, "clothrepair::add_cloth_folds", "add_cloth_folds", finer, fold_width=2.6)
    fixed = add(geo, "clothrepair::repair_cloth_on_body", "repair_on_body", folds, arm)
    result = add(geo, "merge", "RESULT", arm, add(geo, "null", "AFTER", fixed))
    result.setDisplayFlag(True)
    result.setRenderFlag(True)
    geo.layoutChildren()
    geo.parm("tx").set(1.5)
    return geo


if __name__ == "__main__":
    build_scene()
    build_elbow()
    target = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "examples", "cloth_repair_example.hip"))
    hou.hipFile.save(target.replace("\\", "/"))
    print("saved", target)
