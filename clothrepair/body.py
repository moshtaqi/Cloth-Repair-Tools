"""Repair Cloth on Body: cloth pushed back out of the body after the solve.

Moves cloth that is inside the body, or too close to it, out along the shortest
way, without simulating again.

What carries the result, and is therefore not exposed:

* **The push is stored, blurred, then applied.** Moving buried points directly
  leaves a crease where moved meets unmoved. Spreading the correction into the
  cloth around it is what makes it read as cloth.
* **Every pass re-measures** from the corrected positions, because blurring
  pulls the deepest points short of clear.

What is easy to get wrong by hand, and the node handles:

* **Units.** Alembics are usually in centimetres; Vellum setups solve at 0.01
  scale. Every distance on the interface is in centimetres and converted, with
  the space detected from the body's size unless it is set.
* **Which mesh is the body** is a path pattern, and matching nothing is an
  error. An empty body would repair nothing and still report clean.
* **Normals.** The input's own normals are rebuilt in the class it had them;
  the working normals never overwrite them.
* **Diagnostics are detail attributes**, so a batch can verify a result
  without anyone looking: buried points before and after, deepest point,
  points moved, cloth too deep to move, and optionally jitter.
"""

from __future__ import annotations

import hou

from .common import (BODY_FILTER, EDGE, NORMAL_CLASS, UNIT_SCALE, blur_steps,
                     easing_off, finish, hem_parm, raise_messages, rebuild_normals,
                     smoothing_parm, spare_float, spread_push, switch, tab,
                     units_menu, unpack_if_packed, wrangle)

NAME = "repair_cloth_on_body"
LABEL = "Repair Cloth on Body"
MIN_INPUTS = 2
INPUTS = ("Cloth", "Body (or a character, filtered by Body Pattern)")
OUTPUTS = ("Cloth",)
MAX_PASSES = 8

# Every distance on the interface is in centimetres. This is what they are
# multiplied by to reach the geometry's own units.
SCALE = 'detail("../unit_scale", "onbody_unit_scale", 0)'

# --- the network -----------------------------------------------------------

INWARD = """
// 1 when the body's polygons face inward: its winding then counts backwards.
// Its volume says so, whatever holes it has.
int n = nprimitives(0);
float volume = 0.0;
vector middle = getbbox_center(0);
for (int i = 0; i < n; i++) {
    vector at = prim(0, "P", i);
    vector normal = prim_normal(0, i, 0.5, 0.5);
    volume += dot(at - middle, normal) * primintrinsic(0, "measuredarea", i);
}
i@onbody_inward = volume < 0.0;
"""

SKIN = """
// Keep the skin you could touch. Where an arm rests inside the torso, the
// nearest surface to buried cloth may be the arm's own buried side, and going
// there is not going out.
foreach (int at; primpoints(0, @primnum)) {
    if (abs(float(point(0, "onbody_wn", at))) <= 1.05) return;
}
removeprim(0, @primnum, 1);
"""

# Distance to the polygons themselves, and winding number for which side. A
# distance field needs a closed body: eye sockets or an open mouth let its
# outside in, and it then calls everything outside.
DEPTH = """
int nearest;
vector uv;
float depth = xyzdist(1, @P, nearest, uv);
if (abs(f@onbody_wn) > 0.5) depth = -depth;
f@onbody_depth = depth;
"""

MEASURE = DEPTH + """
// Negative is inside. The way out is to the nearest skin, and on past it.
float clearance = chf("clearance");
v@onbody_fix = {0, 0, 0};
i@onbody_beyond = depth < -chf("max_depth");
if (depth < clearance && !i@onbody_beyond) {
    vector away = (@P - primuv(1, "P", nearest, uv)) * (depth < 0.0 ? -1.0 : 1.0);
    if (abs(depth) < chf("eps")) {
        // On the skin, where the offset has no direction to give.
        away = prim_normal(1, nearest, uv.x, uv.y);
        if (detail(2, "onbody_inward", 0)) away = -away;
    }
    v@onbody_fix = normalize(away) * (clearance - depth);
}

// Skin can come through the middle of a polygon with every corner clear of it.
// So the faces and edges around the point are looked at too, and where one of
// them dips under the skin all its corners rise.
if (depth >= 0.0) {
    vector between[];
    foreach (int prim; pointprims(0, @ptnum)) append(between, vector(prim(0, "P", prim)));
    foreach (int other; neighbours(0, @ptnum)) append(between, (@P + vector(point(0, "P", other))) * 0.5);
    float flip = detail(2, "onbody_inward", 0) ? -1.0 : 1.0;
    float need = length(v@onbody_fix);
    foreach (vector at; between) {
        int prim;
        vector near_uv;
        float dist = xyzdist(1, at, prim, near_uv, chf("max_depth"));
        if (prim < 0) continue;
        vector up = prim_normal(1, prim, near_uv.x, near_uv.y) * flip;
        // This close to the skin, its normal says which side this is.
        float side = dot(at - primuv(1, "P", prim, near_uv), up) < 0.0 ? -dist : dist;
        float lift = 0.5 * clearance - side;
        if (lift > need) {
            need = lift;
            v@onbody_fix = normalize(up) * lift;
        }
    }
}
"""

APPLY = """
@P += v@onbody_fix;
"""

REPORT_BEFORE = """
int n = npoints(0);
int buried = 0;
int beyond = 0;
float worst = 0.0;
for (int i = 0; i < n; i++) {
    float d = point(0, "onbody_depth", i);
    if (d < 0.0) {
        buried += 1;
        worst = min(worst, d);
    }
    beyond += point(0, "onbody_beyond", i);
}
i@onbody_buried_before = buried;
f@onbody_worst_before = worst;
i@onbody_beyond_depth = beyond;
"""

REPORT_AFTER = """
int n = npoints(0);
int buried = 0;
int moved = 0;
float worst = 0.0;
float largest = 0.0;
float eps = chf("eps");
for (int i = 0; i < n; i++) {
    float d = point(0, "onbody_depth", i);
    if (d < 0.0) {
        buried += 1;
        worst = min(worst, d);
    }
    vector now = point(0, "P", i);
    vector was = point(1, "P", i);
    float move = length(now - was);
    if (move > eps) moved += 1;
    largest = max(largest, move);
}
i@onbody_buried_after = buried;
f@onbody_worst_after = worst;
i@onbody_moved = moved;
f@onbody_max_move = largest;
i@onbody_points = n;
f@onbody_unit_scale = chf("unit_scale");
"""

HIGHLIGHT = """
// Red: still inside the body. Yellow: moved by the repair. Grey: untouched.
vector was = point(1, "P", @ptnum);
float move = length(@P - was);
if (f@onbody_depth < 0.0) {
    v@Cd = {1, 0, 0};
} else if (move > chf("eps")) {
    v@Cd = {1, 0.85, 0};
} else {
    v@Cd = {0.6, 0.6, 0.6};
}
"""

OFFSET = """
vector was = point(1, "P", @ptnum);
v@onbody_offset = @P - was;
"""

TEMPORAL = """
// Each frame is corrected on its own, so how the correction changes from the
// previous frame is what would show as shimmer, and what velocity lacks.
if (npoints(1) != npoints(0)) return;
vector before = point(1, "onbody_offset", @ptnum);
vector change = v@onbody_offset - before;
v@onbody_change = change;
if (chi("../update_v") && haspointattrib(0, "v")) {
    vector velocity = point(0, "v", @ptnum);
    setpointattrib(0, "v", @ptnum, velocity + change * chf("fps"));
}
"""

JITTER = """
// Measured absolutely, against the size of the correction -- not as a ratio
// against how far the cloth moved, which manufactures alarm in any frame
// where the character is nearly still. Over points corrected by more than
// 0.02 cm, so the numbers compare between runs.
int n = npoints(0);
int moved = 0;
float changed = 0.0;
float corrected = 0.0;
float eps = chf("eps");
for (int i = 0; i < n; i++) {
    vector correction = point(0, "onbody_offset", i);
    float offset = length(correction);
    if (offset <= eps) continue;
    moved += 1;
    corrected += offset;
    vector change = point(0, "onbody_change", i);
    changed += length(change);
}
f@onbody_jitter = moved > 0 ? changed / moved : 0.0;
f@onbody_jitter_ratio = corrected > 0.0 ? changed / corrected : 0.0;
"""

WORKING_POINT_ATTRIBS = ("onbody_depth onbody_wn onbody_fix onbody_beyond "
                         "onbody_offset onbody_change")


def winding(container, name, points, body):
    """How far each point is inside the body: 1 is wholly in, 0 wholly out."""
    node = container.createNode("windingnumber", name)
    node.setInput(0, points)
    node.setInput(1, body)
    node.parm("attrib").set("onbody_wn")
    return node


def build(container):
    """Wire the asset's guts. Expressions refer to the asset's parameters."""
    indirect = container.indirectInputs()
    cloth_in, character_in = indirect[0], indirect[1]

    # --- the body: all of it for inside and outside, its skin for distance
    body = unpack_if_packed(container, "body", character_in, "onbody")
    body = wrangle(container, "body_only", BODY_FILTER, 1, body)
    scale = wrangle(container, "unit_scale", UNIT_SCALE % {
        "prefix": "onbody",
        "empty": '"Body Pattern \'%s\' matched nothing on input 2. An empty body "\n'
                 '          "would repair nothing and still report the cloth clean.", '
                 'chs("../body_pattern")'}, 0, body)

    inward = wrangle(container, "facing", INWARD, 0, scale)
    skin = wrangle(container, "outer_skin", SKIN, 1,
                   winding(container, "body_winding", scale, scale))

    # --- the cloth ------------------------------------------------------
    unpack_cloth = unpack_if_packed(container, "cloth", cloth_in, "onbody")
    nclass = wrangle(container, "normal_class", NORMAL_CLASS % {"prefix": "onbody"},
                     0, unpack_cloth)

    wrangle(container, "cloth_edge", EDGE % {"prefix": "onbody"}, 0, nclass)

    upstream = nclass
    report_before = None
    for index in range(1, MAX_PASSES + 1):
        measure = wrangle(
            container, "measure_%d" % index, MEASURE, 2,
            winding(container, "side_%d" % index, upstream, scale), skin, inward)
        spare_float(measure, "clearance", 'ch("../clearance") * %s' % SCALE)
        spare_float(measure, "max_depth", 'ch("../max_depth") * %s' % SCALE)
        spare_float(measure, "eps", "0.0001 * %s" % SCALE)
        stage = measure
        if index == 1:
            report_before = wrangle(container, "report_before", REPORT_BEFORE,
                                    0, measure)
            stage = report_before

        spread = spread_push(
            container, str(index), stage, "onbody_fix",
            blur_steps('ch("../smoothing") * %s * %s' % (SCALE, easing_off(index)),
                       'detail("../cloth_edge", "onbody_edge", 0)'), SCALE)

        apply_fix = wrangle(container, "apply_%d" % index, APPLY, 2, spread)

        if index == 1:
            upstream = apply_fix
            continue
        # Passes past the requested count are switched around, so they cost
        # nothing: a switch only cooks the input it selects.
        gate = container.createNode("switch", "pass_%d" % index)
        gate.setInput(0, upstream)
        gate.setInput(1, apply_fix)
        gate.parm("input").setExpression('ch("../passes") >= %d' % index,
                                         hou.exprLanguage.Hscript)
        upstream = gate

    # --- verification ---------------------------------------------------
    final = wrangle(container, "final_depth", DEPTH, 2,
                    winding(container, "final_side", upstream, scale), skin)
    report_after = wrangle(container, "report_after", REPORT_AFTER, 0,
                           final, unpack_cloth)
    spare_float(report_after, "eps", "0.001 * %s" % SCALE)
    spare_float(report_after, "unit_scale", SCALE)

    colour = wrangle(container, "highlight", HIGHLIGHT, 2, report_after,
                     unpack_cloth)
    spare_float(colour, "eps", "0.001 * %s" % SCALE)
    show = container.createNode("switch", "show_highlight")
    show.setInput(0, report_after)
    show.setInput(1, colour)
    show.parm("input").setExpression('ch("../highlight")',
                                     hou.exprLanguage.Hscript)

    offset = wrangle(container, "offset", OFFSET, 2, show, unpack_cloth)
    previous = container.createNode("timeshift", "previous_frame")
    previous.setFirstInput(offset)
    previous.parm("frame").deleteAllKeyframes()
    previous.parm("frame").setExpression("$FF - 1", hou.exprLanguage.Hscript)
    temporal = wrangle(container, "temporal", TEMPORAL, 2, offset, previous)
    spare_float(temporal, "fps", "$FPS")
    jitter = wrangle(container, "jitter", JITTER, 0, temporal)
    spare_float(jitter, "eps", "0.02 * %s" % SCALE)
    # The previous frame costs a second cook of everything above, so it is
    # only taken when something asks for it.
    use_time = container.createNode("switch", "use_previous_frame")
    use_time.setInput(0, offset)
    use_time.setInput(1, jitter)
    use_time.parm("input").setExpression(
        'ch("../update_v") || ch("../measure_jitter")',
        hou.exprLanguage.Hscript)

    # --- delivery -------------------------------------------------------
    normals = rebuild_normals(container, use_time, "normal_class", "onbody")

    tidy = container.createNode("attribdelete", "tidy")
    tidy.setFirstInput(normals)
    tidy.parm("ptdel").set(WORKING_POINT_ATTRIBS)
    tidy.parm("dtldel").setExpression(
        'ifs(ch("../keep_diagnostics"), "onbody_nclass onbody_packed", "onbody_*")',
        hou.exprLanguage.Hscript)

    beyond = 'detail("../report_before", "onbody_beyond_depth", 0)'
    after = 'detail("../report_after", "onbody_buried_after", 0)'
    finish(container, raise_messages(container, tidy, (
        ("warn", "%s > 0" % beyond,
         "`%s` cloth point(s) are further inside the body than Max Depth, so "
         "they were left where they are. Raise it if they belong outside."
         % beyond),
        ("warn", "%s > %s" % (after, beyond),
         "`%s` cloth point(s) are still inside the body after the last pass. "
         "Where the body passes through itself, an arm pressed into the chest, "
         "there is no room for the cloth between. Otherwise raise Passes."
         % after),
    )))


def interface():
    """The parameters, in the order they get dialled in."""
    folders = []

    polish = tab("repair_folder", "Repair")
    polish.addParmTemplate(units_menu())
    polish.addParmTemplate(hou.StringParmTemplate(
        "body_pattern", "Body Pattern", 1, default_value=("*",),
        help="Path patterns, space separated, picking the body out of input "
             "2. Only the body should push cloth, so when input 2 is a whole "
             "character, name its body mesh here. A mesh without a path "
             "attribute is taken whole. Matching nothing is an error."))
    polish.addParmTemplate(hou.FloatParmTemplate(
        "clearance", "Clearance (cm)", 1, default_value=(0.1,),
        min=0.0, max=1.0,
        help="How far outside the body cloth lands. Cloth closer than this is "
             "pushed out too."))
    polish.addParmTemplate(hou.FloatParmTemplate(
        "max_depth", "Max Depth (cm)", 1, default_value=(5.0,),
        min=0.5, max=20.0,
        help="Cloth further inside the body than this is left alone, and the "
             "node warns. Past the middle of a limb the nearest way out is "
             "the wrong side."))
    polish.addParmTemplate(hou.IntParmTemplate(
        "passes", "Passes", 1, default_value=(3,), min=1, max=MAX_PASSES,
        min_is_strict=True, max_is_strict=True,
        help="Each pass re-measures from the corrected cloth. Blurring pulls "
             "the deepest points short of clear, so one pass never finishes."))
    polish.addParmTemplate(smoothing_parm(
        "How far the correction spreads into the cloth around it, easing "
             "off to none on the last pass. Too "
             "little leaves a crease where moved cloth meets unmoved."))
    polish.addParmTemplate(hem_parm())
    folders.append(polish)

    output = tab("output_folder", "Output")
    output.addParmTemplate(hou.ToggleParmTemplate(
        "keep_diagnostics", "Keep Diagnostics", 1,
        help="Detail attributes: onbody_buried_before/after, "
             "onbody_worst_before/after, onbody_moved, onbody_max_move, "
             "onbody_beyond_depth, onbody_unit_scale, and onbody_jitter / "
             "onbody_jitter_ratio when measured."))
    output.addParmTemplate(hou.ToggleParmTemplate(
        "highlight", "Highlight Points", 0,
        help="Colours the cloth: red still inside, yellow moved, grey "
             "untouched. Overwrites Cd -- for review, not delivery."))
    output.addParmTemplate(hou.ToggleParmTemplate(
        "update_v", "Update Velocity", 0,
        help="Adds the correction's change since the previous frame to v, so "
             "motion blur agrees with the moved cloth. Cooks the previous "
             "frame as well."))
    output.addParmTemplate(hou.ToggleParmTemplate(
        "measure_jitter", "Measure Jitter", 0,
        help="onbody_jitter: how far the correction moves per frame, in "
             "scene units, over points corrected by more than 0.02 cm. "
             "onbody_jitter_ratio: that against the correction's own size. "
             "Judge the absolute number against what a pixel covers at the "
             "camera. Cooks the previous frame as well."))
    folders.append(output)

    notes = tab("notes_folder", "Notes")
    notes.addParmTemplate(hou.LabelParmTemplate(
        "notes", "",
        column_labels=(
            "Input 1: the simulated cloth. Input 2: the character; the body",
            "is picked out of it by Body Pattern.",
            "",
            "Known gaps:",
            " - Cloth between two body parts that overlap has no room to go to.",
            " - It is cosmetic: corrected cloth no longer obeys the solver.",
            " - v goes stale unless Update Velocity is on.",
            "",
            "Put Add Cloth Folds before this, not after: folds can push cloth",
            "back into the body.",
        )))
    folders.append(notes)

    return folders


HELP = """= Repair Cloth on Body =

\"\"\"Pushes simulated cloth back out of the body after the solve.\"\"\"

Vellum lets the body through the garment at its openings -- cuffs, collars,
shoulder caps. This moves cloth that is inside the body, or closer than the
clearance, out along the shortest way, without re-simulating.

The correction is stored, blurred into the surrounding cloth, then applied,
and the whole thing repeats for each pass. Moving buried points directly would
leave a crease.

@inputs

Cloth:
    The simulated garments. Every point may move.

Character:
    The character, or just the body. Body Pattern picks the body by path.

@parameters

Geometry Is In:
    Every distance is given in centimetres and converted to the scene's units.

Body Pattern:
    Matching nothing is an error, not a silent no-op.

Max Depth:
    Cloth further inside than this is left alone, and the node warns.

Keep Hems Together:
    Cloth this close to other cloth of the same garment moves with it.

== Diagnostics ==

Detail attributes, so a batch can check the result: `onbody_buried_before`,
`onbody_buried_after`, `onbody_worst_before`, `onbody_worst_after`,
`onbody_moved`, `onbody_max_move`, `onbody_beyond_depth`, `onbody_unit_scale`,
and with Measure Jitter on, `onbody_jitter` and `onbody_jitter_ratio`.

== Known gaps ==

* Where the body passes through itself, an arm pressed into the chest, there is
  no room for the cloth between and some of it stays buried. The node warns.
* It is cosmetic: corrected cloth no longer obeys the solver.
* `v` goes stale unless Update Velocity is on.
"""
