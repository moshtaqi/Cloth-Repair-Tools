"""Repair Collider: a body that does not pass through itself.

Pulls apart the parts of a collision body that pass through each other --
an arm sunk into the torso at the armpit, forearms through the belly, a chin
through the neck -- and leaves a gap between them, before the body reaches the
Vellum solver. Cloth caught between two surfaces that overlap has nowhere to
be, and gets pinched or pushed through.

Input 1 is the collision geometry, input 2 an optional SDF of it. What carries
the result:

* **Buried points are found by winding number, not by the SDF.** A VDB of a
  self-intersecting mesh measures distance to the nearest polygon, and for an
  arm point sunk in the torso that polygon is its own, at distance zero. On a
  test character the SDF saw 258 of the 1955 buried points. The generalized
  winding number does not care: a point on the surface reads 0.5, a point on
  the surface and inside another part 1.5. The SDF stays as an option.
* **How far comes from a ray.** From each buried point, along the push
  direction, the first surface facing against it is where it leaves the part
  it is sunk into. That distance is the overlap.
* **Both sides retreat half.** The arm point and the torso point under it each
  measure the same overlap, and each moves half of it plus half the gap, so the
  two surfaces end up the gap apart.
* **A fold is never kept.** Each pass is checked by winding number again, and
  wherever it turned the surface inside out -- an ear or a finger thinner than
  the gap -- it is withdrawn. That part stays slightly buried, which the cloth
  never notices.
* **Blur the push, not the geometry, and repeat** -- as Repair Cloth on Body
  does. The correction is spread into the surrounding surface before it is
  applied, so there is no crease, and each pass measures again from the
  corrected surface, because blurring leaves the deepest points short.

The direction is a menu. Inward (-N) is the one that separates two parts;
Outward (+N) is the same thing for a mesh whose normals point in; Gradient
moves points out along the SDF.
"""

from __future__ import annotations

import hou

from .common import (EDGE, NORMAL_CLASS, UNIT_SCALE, blur_steps, easing_off,
                     finish, hscript, raise_messages, rebuild_normals,
                     smoothing_parm, spare_float, switch, tab, units_menu,
                     unpack_if_packed, working_normals, wrangle)

NAME = "repair_collider"
LABEL = "Repair Collider"
MIN_INPUTS = 1
INPUTS = ("Collision Geometry", "SDF (optional)")
OUTPUTS = ("Collider",)
MAX_PASSES = 8

# Every distance on the interface is in centimetres. This is what they are
# multiplied by to reach the geometry's own units.
SCALE = 'detail("../unit_scale", "isect_unit_scale", 0)'

# The SDF is only built and read when something uses it.
USES_FIELD = 'ch("../detect") == 1 || ch("../direction") == 2'

# --- the network -----------------------------------------------------------

SDF_CHECK = """
// 0: nothing wired, so the node builds its own. 1: a volume to use.
// -1: something wired that is not a volume.
i@isect_sdf = 0;
if (nprimitives(0) > 0) {
    string kind = primintrinsic(0, "typename", 0);
    i@isect_sdf = (kind == "VDB" || kind == "Volume") ? 1 : -1;
}
"""

MEASURE = """
// Distance along dir to the first surface that faces against this point's
// own normal, or -1 when there is none within reach. From a buried point
// that is where it leaves the part it is sunk into; from a point on the
// surface, looking out, it is the next part across the gap. Surfaces facing
// the other way are passed through.
//
// Both normals come from the winding, so they turn over together: the test
// holds for a mesh with reversed normals too, which is what Outward is for.
float opposing(vector from; vector dir; float reach; vector own; float eps) {
    float travelled = eps;
    for (int step = 0; step < 16; step++) {
        float left = reach - travelled;
        if (left <= 0.0) break;
        vector hit, uvw;
        int prim = intersect(0, from + dir * travelled, dir * left, hit, uvw);
        if (prim < 0) break;
        float t = distance(from, hit);
        if (dot(prim_normal(0, prim, uvw.x, uvw.y), own) < 0.0) return t;
        travelled = t + eps;
    }
    return -1.0;
}

// Surfaces crossed on the way out of the body. Odd: the point is inside
// another part. Guards SDF detection, where a field misreads thin places --
// at 0.4 cm voxels a test character's neck read as buried at 800 points that
// were not -- and a point wrongly taken for buried pushes itself through its
// own limb.
int crossings(vector from; vector dir; float reach; float eps) {
    int count = 0;
    float travelled = eps;
    for (int step = 0; step < 64; step++) {
        float left = reach - travelled;
        if (left <= 0.0) break;
        vector hit, uvw;
        if (intersect(0, from + dir * travelled, dir * left, hit, uvw) < 0) break;
        count += 1;
        travelled = distance(from, hit) + eps;
    }
    return count;
}

float gap = chf("gap");
float reach = chf("max_depth");
float eps = chf("eps");
int mode = chi("../direction");

// 0 clear, 1 buried, 2 closer than the gap, 3 buried with no way out found.
i@isect_state = 0;
f@isect_short = 0.0;
f@isect_overlap = 0.0;
v@isect_fix = {0, 0, 0};
float depth = nprimitives(1) > 0 ? volumesample(1, 0, @P) : 0.0;
f@isect_depth = depth;

vector own = v@isect_N;
if (length(own) < 1e-6) return;     // an unused point: no surface to move
own = normalize(own);
vector push = mode == 0 ? -own : own;

int buried;
if (chi("../detect") == 0) {
    // 0.5 from its own surface, one more for each part it is inside.
    buried = f@isect_wn > 1.0;
} else {
    // Looking away from its own part: into the part it may be buried in.
    vector across = mode == 2 ? own : -push;
    buried = depth < -chf("tolerance") &&
             crossings(@P, across, chf("far"), eps) % 2 == 1;
}

if (mode == 2) {
    // Out along the SDF, by its own depth reading. A buried surface reads
    // near zero there, so this mostly moves by half the gap.
    if (!buried) return;
    vector out = nprimitives(1) > 0 ? volumegradient(1, 0, @P) : {0, 0, 0};
    if (length(out) < 1e-6) {
        i@isect_state = 3;
        return;
    }
    i@isect_state = 1;
    f@isect_overlap = -depth;
    f@isect_short = 0.5 * gap - depth;
    v@isect_fix = normalize(out) * f@isect_short;
    return;
}

if (buried) {
    i@isect_was = 1;
    float overlap = opposing(@P, push, reach, own, eps);
    if (overlap < 0.0) {
        i@isect_state = 3;
        return;
    }
    // The point across measures the same overlap and moves the other way.
    i@isect_state = 1;
    f@isect_overlap = overlap;
    f@isect_short = overlap + gap;
    v@isect_fix = push * 0.5 * f@isect_short;
} else if ((chi("../open_contacts") || i@isect_was) && gap > 0.0) {
    // Barely clear is not clear: what was buried goes on until it has its gap.
    float apart = opposing(@P, -push, gap, own, eps);
    if (apart < 0.0) return;
    i@isect_state = 2;
    f@isect_short = gap - apart;
    v@isect_fix = push * 0.5 * f@isect_short;
}
"""

APPLY = """
@P += v@isect_fix;
// Cleared, or points outside the group would carry this pass's blurred push
// into the next pass and move twice.
v@isect_fix = {0, 0, 0};
"""

HOLD = """
// A pass that folds the surface through itself has made it worse, whatever
// else it fixed. On a test character an ear sunk 0.1 cm into the head is
// thinner than the gap, and pushing it clear turned it inside out.
float was = point(1, "isect_wn", @ptnum);
f@isect_hold = f@isect_wn_after < -0.25 && was >= -0.25;
if (f@isect_hold > 0.0) i@isect_held = 1;
"""

WITHDRAW = """
// The fold and the ring around it go back to where the pass found them, and
// the withdrawal fades out beyond that. Sending back only the folded points
// leaves the fold: their neighbours have still moved.
float weight = clamp(4.0 * f@isect_hold, 0.0, 1.0);
@P = lerp(@P, point(1, "P", @ptnum), weight);
"""

# Shared by both reports: the counts, over the points a polygon uses.
COUNT = """
int n = npoints(0);
int buried = 0;
int no_exit = 0;
int close = 0;
int tangled = 0;
float deepest = 0.0;
float eps = chf("eps");
for (int i = 0; i < n; i++) {
    int state = point(0, "isect_state", i);
    if (state == 1 || state == 3) {
        buried += 1;
        deepest = max(deepest, point(0, "isect_overlap", i));
    }
    no_exit += state == 3;
    close += state == 2 && point(0, "isect_short", i) > eps;
    // Surface folded through itself reads below zero.
    tangled += point(0, "isect_wn", i) < -0.25;
}
"""

REPORT_BEFORE = COUNT + """
i@isect_buried_before = buried;
i@isect_no_exit = no_exit;
i@isect_close_before = close;
i@isect_tangled_before = tangled;
f@isect_overlap_before = deepest;
"""

REPORT_AFTER = COUNT + """
int moved = 0;
float largest = 0.0;
for (int i = 0; i < n; i++) {
    vector now = point(0, "P", i);
    vector was = point(1, "P", i);
    float move = length(now - was);
    if (move > eps) moved += 1;
    largest = max(largest, move);
}
i@isect_buried_after = buried;
i@isect_close_after = close;
i@isect_tangled_after = tangled;
f@isect_overlap_after = deepest;
i@isect_moved = moved;
int held = 0;
for (int i = 0; i < n; i++) held += point(0, "isect_held", i);
i@isect_held = held;
f@isect_max_move = largest;
i@isect_points = n;
f@isect_unit_scale = chf("unit_scale");
"""

HIGHLIGHT = """
// Red: still inside another part. Yellow: moved by the fix. Grey: untouched.
vector was = point(1, "P", @ptnum);
float move = length(@P - was);
if (i@isect_state == 1 || i@isect_state == 3) {
    v@Cd = {1, 0, 0};
} else if (move > chf("eps")) {
    v@Cd = {1, 0.85, 0};
} else {
    v@Cd = {0.6, 0.6, 0.6};
}
"""

WORKING_POINT_ATTRIBS = ("isect_N isect_wn isect_wn_after isect_fix "
                         "isect_depth isect_state isect_short isect_overlap "
                         "isect_hold isect_held isect_was")


def distance_field(container, name, source):
    """A signed distance field of the collider as it stands at `source`."""
    field = container.createNode("vdbfrompolygons", name)
    field.setFirstInput(source)
    field.parm("builddistance").set(1)
    field.parm("distancename").set("surface")
    field.parm("voxelsize").setExpression(
        'ch("../voxel") * %s' % SCALE, hou.exprLanguage.Hscript)
    # Detection only reads the sign, and the interior past the band keeps its
    # sign. Gradient reads the depth itself, so it needs the band to reach.
    field.parm("interiorbandvoxels").setExpression(
        'if(ch("../direction") == 2, '
        'max(4, ceil(ch("../max_depth") / ch("../voxel")) + 1), 4)',
        hou.exprLanguage.Hscript)
    return field


def field_if_used(container, name, field, nothing):
    # A switch only cooks the input it selects, so an unused field costs
    # nothing.
    pick = container.createNode("switch", name)
    pick.setInput(0, nothing)
    pick.setInput(1, field)
    pick.parm("input").setExpression(USES_FIELD, hou.exprLanguage.Hscript)
    return pick


def winding(container, name, source):
    """Each point's winding number against the collider it sits on."""
    normals = working_normals(container, "normals_%s" % name, source, "isect_N")
    wn = container.createNode("windingnumber", "winding_%s" % name)
    wn.setInput(0, normals)
    wn.setInput(1, normals)
    wn.parm("attrib").set("isect_wn")
    return wn


def hold_folds(container, index, moved, before):
    """Withdraw the pass wherever it folded the surface through itself."""
    # Twice: a withdrawal can leave the edge of a fold behind.
    for attempt in (1, 2):
        name = "%d_%d" % (index, attempt)
        check = container.createNode("windingnumber", "fold_check_%s" % name)
        check.setInput(0, moved)
        check.setInput(1, moved)
        check.parm("attrib").set("isect_wn_after")
        hold = wrangle(container, "hold_%s" % name, HOLD, 2, check, before)
        ease = container.createNode("attribblur", "ease_%s" % name)
        ease.setFirstInput(hold)
        ease.parm("attributes").set("isect_hold")
        ease.parm("iterations").set(3)
        moved = wrangle(container, "withdraw_%s" % name, WITHDRAW, 2, ease,
                        before)
    return moved


def measure_node(container, name, source, field):
    measure = wrangle(container, name, MEASURE, 2, source, field)
    measure.parm("group").setExpression('chs("../group")',
                                        hou.exprLanguage.Hscript)
    measure.parm("grouptype").set("points")
    spare_float(measure, "tolerance", 'ch("../tolerance") * %s' % SCALE)
    spare_float(measure, "gap", 'ch("../gap") * %s' % SCALE)
    spare_float(measure, "max_depth", 'ch("../max_depth") * %s' % SCALE)
    spare_float(measure, "eps", "0.005 * %s" % SCALE)
    spare_float(measure, "far", "1000 * %s" % SCALE)
    return measure


def build(container):
    """Wire the asset's guts. Expressions refer to the asset's parameters."""
    indirect = container.indirectInputs()
    collider_in, sdf_in = indirect[0], indirect[1]

    # --- the collider ---------------------------------------------------
    collider = unpack_if_packed(container, "collider", collider_in, "isect")
    scale = wrangle(
        container, "unit_scale",
        UNIT_SCALE % {"prefix": "isect", "empty":
                      '"Input 1 has no primitives. There is no surface to repair."'},
        0, collider)
    nclass = wrangle(container, "normal_class", NORMAL_CLASS % {"prefix": "isect"},
                     0, scale)

    # --- the first field: yours if wired, otherwise built here ----------
    nothing = container.createNode("null", "no_field")
    given = container.createNode("null", "sdf_in")
    given.setFirstInput(sdf_in)
    sdf_check = wrangle(container, "sdf_check", SDF_CHECK, 0, given)
    first_field = container.createNode("switch", "first_field")
    first_field.setInput(0, distance_field(container, "field_1", nclass))
    first_field.setInput(1, given)
    first_field.parm("input").setExpression(
        'detail("../sdf_check", "isect_sdf", 0) == 1',
        hou.exprLanguage.Hscript)

    # --- the passes -----------------------------------------------------
    wrangle(container, "collider_edge", EDGE % {"prefix": "isect"}, 0, nclass)
    upstream = nclass
    for index in range(1, MAX_PASSES + 1):
        wn = winding(container, str(index), upstream)
        # After the first pass the surface has moved and your SDF no longer
        # describes it, so every later pass measures against a fresh field.
        field = (first_field if index == 1 else
                 distance_field(container, "field_%d" % index, upstream))
        measure = measure_node(
            container, "measure_%d" % index, wn,
            field_if_used(container, "use_field_%d" % index, field, nothing))
        stage = measure
        if index == 1:
            stage = wrangle(container, "report_before", REPORT_BEFORE, 0,
                            measure)
            spare_float(stage, "eps", "0.01 * %s" % SCALE)

        blur = container.createNode("attribblur", "spread_%d" % index)
        blur.setFirstInput(stage)
        blur.parm("attributes").set("isect_fix")
        hscript(blur.parm("iterations"),
                blur_steps('ch("../smoothing") * %s * %s' % (SCALE, easing_off(index)),
                           'detail("../collider_edge", "isect_edge", 0)'))

        apply_fix = wrangle(container, "apply_%d" % index, APPLY, 2, blur)
        apply_fix = hold_folds(container, index, apply_fix, wn)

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

    # --- verification: measured again, moving nothing --------------------
    final = measure_node(
        container, "final_measure", winding(container, "final", upstream),
        field_if_used(container, "use_final_field",
                      distance_field(container, "final_field", upstream),
                      nothing))
    report_after = wrangle(container, "report_after", REPORT_AFTER, 0,
                           final, nclass)
    spare_float(report_after, "eps", "0.01 * %s" % SCALE)
    spare_float(report_after, "unit_scale", SCALE)

    colour = wrangle(container, "highlight", HIGHLIGHT, 2, report_after,
                     nclass)
    spare_float(colour, "eps", "0.01 * %s" % SCALE)
    show = container.createNode("switch", "show_highlight")
    show.setInput(0, report_after)
    show.setInput(1, colour)
    show.parm("input").setExpression('ch("../highlight")',
                                     hou.exprLanguage.Hscript)

    # --- delivery -------------------------------------------------------
    normals = rebuild_normals(container, show, "normal_class", "isect")

    tidy = container.createNode("attribdelete", "tidy")
    tidy.setFirstInput(normals)
    tidy.parm("ptdel").set(WORKING_POINT_ATTRIBS)
    tidy.parm("dtldel").setExpression(
        'ifs(ch("../keep_diagnostics"), "isect_nclass isect_packed", "isect_*")',
        hou.exprLanguage.Hscript)

    before = 'detail("../report_before", "%s", 0)'
    after = 'detail("../report_after", "%s", 0)'
    sdf = 'detail("../sdf_check", "isect_sdf", 0)'
    messages = (
        ("error", "%s == -1" % sdf,
         "Input 2 is not a volume. Wire a VDB SDF of the collider there, or "
         "leave it empty and the node builds its own."),
        ("warn", "%s > 0" % (before % "isect_no_exit"),
         "`%s` buried point(s) found no surface to leave through within Max "
         "Depth, so they did not move. Raise Max Depth, or check Direction."
         % (before % "isect_no_exit")),
        # Points held back from folding stay buried by design, so only more
        # than that is worth a warning.
        ("warn", "%s > %s" % (after % "isect_buried_after",
                              after % "isect_held"),
         "`%s` point(s) are still inside another part after the last pass, "
         "`%s` of them held back so they would not fold. Raise Passes, or "
         "lower Smoothing."
         % (after % "isect_buried_after", after % "isect_held")),
        ("warn", "%s > %s" % (after % "isect_tangled_after",
                              before % "isect_tangled_before"),
         "The fix folded the surface through itself: `%s` point(s) now read "
         "a winding number below zero, against `%s` before. Lower the Gap, "
         "turn off Open Near Contacts, or limit it with a Group."
         % (after % "isect_tangled_after", before % "isect_tangled_before")),
        ("warn", 'ch("../detect") == 1 && ch("../tolerance") < '
                 '0.5 * ch("../voxel")',
         "Tolerance is under half the Voxel Size. The field is only that "
         "accurate, so plain surface reads as buried."),
        ("warn", "%s == 1 && !(%s)" % (sdf, USES_FIELD),
         "Input 2 is not used: Detection is Winding Number and Direction is "
         "not Gradient."),
    )
    finish(container, raise_messages(container, tidy, messages))


def interface():
    """The parameters, in the order they get dialled in."""
    folders = []

    fix = tab("fix_folder", "Fix")
    fix.addParmTemplate(units_menu())
    fix.addParmTemplate(hou.StringParmTemplate(
        "group", "Group", 1, default_value=("",),
        help="Point group to fix. Empty fixes the whole collider."))
    fix.addParmTemplate(hou.MenuParmTemplate(
        "detect", "Detection",
        ("winding", "sdf"),
        ("Winding Number", "SDF (input 2, or built here)"),
        default_value=0,
        help="Winding Number finds every point that is inside another part. "
             "The SDF misses most of them: it measures distance to the "
             "nearest polygon, and a buried point's nearest polygon is its "
             "own. On a test character it saw 258 of 1955."))
    fix.addParmTemplate(hou.MenuParmTemplate(
        "direction", "Direction",
        ("inward", "outward", "gradient"),
        ("Inward (-N)", "Outward (+N) - normals point in",
         "Out along the SDF (gradient)"),
        default_value=0,
        help="Inward: each buried point retreats into its own part, so both "
             "sides of an overlap pull back and leave the gap. Outward: the "
             "same, for a mesh whose normals point into the body. Gradient: "
             "out along the SDF by its depth reading; "
             "a buried surface reads near zero, so it mostly moves by half "
             "the gap."))
    fix.addParmTemplate(hou.FloatParmTemplate(
        "gap", "Gap (cm)", 1, default_value=(1.5,), min=0.0, max=5.0,
        help="How far apart two parts end up. Give the cloth room: about "
             "the cloth's thickness."))
    fix.addParmTemplate(hou.ToggleParmTemplate(
        "open_contacts", "Open Near Contacts", 0,
        help="Also push apart parts that do not overlap but are closer than "
             "the Gap -- an arm resting on the side. Inward and Outward "
             "only. On a whole test character it folded the feet and neck "
             "through themselves; use it with a Group."))
    fix.addParmTemplate(hou.FloatParmTemplate(
        "max_depth", "Max Depth (cm)", 1, default_value=(10.0,),
        min=1.0, max=30.0,
        help="How far a buried point looks for the surface it leaves "
             "through. Overlaps of 5 to 7 cm are common at the armpit; when "
             "the node warns that points found no way out, raise this."))
    fix.addParmTemplate(hou.IntParmTemplate(
        "passes", "Passes", 1, default_value=(6,), min=1, max=MAX_PASSES,
        min_is_strict=True, max_is_strict=True,
        help="Each pass measures again from the corrected surface. Blurring "
             "pulls the deepest points short, so one pass never finishes."))
    fix.addParmTemplate(smoothing_parm(
        "How far the push spreads into the surface around it, easing off "
        "to none on the last pass. Too little leaves a crease."))
    folders.append(fix)

    field = tab("field_folder", "SDF")
    field.addParmTemplate(hou.LabelParmTemplate(
        "field_note", "",
        column_labels=("Used by SDF detection and the Gradient direction.",)))
    field.addParmTemplate(hou.FloatParmTemplate(
        "voxel", "Voxel Size (cm)", 1, default_value=(0.2,),
        min=0.05, max=2.0,
        help="Resolution of the fields built here: the first one when input "
             "2 is empty, and every later pass's. An SDF on input 2 is used "
             "for the first pass at its own resolution. On a test character "
             "0.4 cm misread the neck; 0.2 cm did not."))
    field.addParmTemplate(hou.FloatParmTemplate(
        "tolerance", "Tolerance (cm)", 1, default_value=(0.3,),
        min=0.0, max=2.0,
        help="SDF detection: how far inside the field a point must read to "
             "count as buried. Each is confirmed by a ray before it moves."))
    folders.append(field)

    output = tab("output_folder", "Output")
    output.addParmTemplate(hou.ToggleParmTemplate(
        "keep_diagnostics", "Keep Diagnostics", 1,
        help="Detail attributes: isect_buried_before/after, "
             "isect_overlap_before/after, isect_close_before/after, "
             "isect_tangled_before/after, isect_no_exit, isect_held, "
             "isect_moved, isect_max_move, isect_unit_scale."))
    output.addParmTemplate(hou.ToggleParmTemplate(
        "highlight", "Highlight Points", 0,
        help="Colours the collider: red still inside another part, yellow "
             "moved, grey untouched. Overwrites Cd -- for review."))
    folders.append(output)

    notes = tab("notes_folder", "Notes")
    notes.addParmTemplate(hou.LabelParmTemplate(
        "notes", "",
        column_labels=(
            "Input 1: the collision geometry. Input 2 (optional): a VDB SDF",
            "of it, for SDF detection or the Gradient direction.",
            "",
            "Put it last before the solver's collision input.",
            "",
            "Each frame is fixed on its own; v is left as it came in.",
        )))
    folders.append(notes)

    return folders


HELP = """= Repair Collider =

\"\"\"Pulls apart the parts of a collision body that pass through each other.\"\"\"

Arms sink into the torso, forearms into the belly, the chin into the neck.
Cloth caught between two overlapping surfaces has nowhere to be. This moves
the buried parts of each surface back into their own side, until the two are
the Gap apart.

Buried points are found by winding number. From each, a ray along the push
direction measures the overlap, and each side moves half of it plus half the
gap. The push is blurred into the surrounding surface, applied, and measured
again for each pass. Wherever a pass folds the surface through itself it is
withdrawn.

@inputs

Collision Geometry:
    The body the cloth collides with.

SDF:
    Optional. A VDB SDF of the same geometry, for SDF detection or the
    Gradient direction. Used for the first pass; later passes measure against
    a field rebuilt from the corrected surface.

@parameters

Detection:
    Winding Number finds every buried point. The SDF measures distance to the
    nearest polygon, and a buried point's nearest polygon is its own, so it
    misses most of them.

Direction:
    Inward (-N) separates two parts. Outward (+N) is the same for a mesh with
    normals pointing in. Gradient moves out along the SDF.

Gap:
    How far apart two parts end up, in centimetres.

Open Near Contacts:
    Also opens parts closer than the Gap that do not overlap. Use a Group.

== Diagnostics ==

Detail attributes, so a batch can check the result: `isect_buried_before`,
`isect_buried_after`, `isect_overlap_before`, `isect_overlap_after`,
`isect_close_before`, `isect_close_after`, `isect_tangled_before`,
`isect_tangled_after`, `isect_no_exit`, `isect_held`, `isect_moved`,
`isect_max_move`, `isect_unit_scale`.

`isect_held` counts points whose push was withdrawn because it folded the
surface through itself -- an ear or finger thinner than the gap. They stay
slightly buried.
"""
