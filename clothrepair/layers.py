"""Repair Cloth Layers: each garment back outside the ones it is worn over.

Pushes each garment back outside the garments it is worn over, after the
point-deformed hi-res has been repaired against the body. The proxy sim keeps
the layers apart, but the hi-res deformed onto it does not: a T-shirt over
pants lets the waistband through wherever the two proxies ran close.

Input 1 is the body, the innermost layer, which never moves. Inputs 2 to 5 are
the garments from the inside out, and each comes out on its own output. What
carries the result:

* **Only the layer that belongs on top moves, and only outward.** Where the
  pants come through the T-shirt it is the T-shirt that is lifted over them,
  never the pants pressed in. Moving outward cannot put cloth into the body,
  and the inner layer -- already repaired against the body -- is left alone.
* **Outward is decided by the body, not by the cloth's normals.** Garments
  arrive with normals facing every way (in testing, 12% of one pair of pants' faced the
  body), so each layer's surface normal is turned to point away from the body
  before anything is measured against it.
* **Only where one layer lies over the other.** Past the edge of a layer the
  nearest point on it is on the rim, and the offset runs along the cloth
  rather than through it; those points are left alone, so a shirt hem below
  the waistband is not pulled onto it.
* **Tucked in reverses it.** A mask on a garment (Tuck Mask) marks where it is
  tucked under the layers inside it; there the inner layer is the one lifted.
* **Blur the push, not the geometry, and repeat** -- as Repair Cloth on Body
  does. Each pass measures again from the corrected layers.
"""

from __future__ import annotations

import hou

from .common import (BODY_FILTER, EDGE, NORMAL_CLASS, UNIT_SCALE, blur_steps,
                     finish, hem_parm, raise_messages, rebuild_normals,
                     smoothing_parm, spare_float, spare_int, spread_push, switch,
                     tab, units_menu, unpack_if_packed, working_normals, wrangle)

NAME = "repair_cloth_layers"
LABEL = "Repair Cloth Layers"
MAX_LAYERS = 4
MIN_INPUTS = 2
INPUTS = ("Body", "Layer 1 (innermost)", "Layer 2", "Layer 3", "Layer 4")
OUTPUTS = ("Layer 1", "Layer 2", "Layer 3", "Layer 4")
MAX_PASSES = 8

# Every distance on the interface is in centimetres. This is what they are
# multiplied by to reach the geometry's own units.
SCALE = 'detail("../unit_scale", "layers_unit_scale", 0)'

# --- the network -----------------------------------------------------------

TAG_PRIMS = """
i@layers_index = chi("layer");
"""

TAG_POINTS = """
i@layers_owner = chi("layer");
v@layers_rest = @P;
// Tucked: a float attribute or a point group of that name. Where it is set,
// this garment goes under the layers inside it instead of over them.
string mask = chs("../tuck_mask");
f@layers_tuck = 0.0;
if (mask != "") {
    if (haspointattrib(0, mask)) {
        f@layers_tuck = point(0, mask, @ptnum);
    } else {
        f@layers_tuck = inpointgroup(0, mask, @ptnum);
    }
}
"""

SNAP_TUCK = """
// A tuck ends where the layer over it ends, at the waistband. Painted by hand
// it stops a little short, and in the ring between, the shirt belongs over the
// pants while the shirt below it belongs under: the two cross there and no
// amount of lifting undoes it. So the mask is carried on from where it was
// painted to the edge of the layer that covers it, and never past it.
float snap = chf("snap");
int me = chi("layer");
if (f@layers_tuck >= 0.5 || snap <= 0.0) return;
int near = 0;
foreach (int other; pcfind(0, "P", @P, snap, 4000)) {
    if (float(point(0, "layers_tuck", other)) >= 0.5) {
        near = 1;
        break;
    }
}
if (!near) return;
for (int inner = 1; inner < me; inner++) {
    int prim;
    vector uv;
    float dist = xyzdist(1, sprintf("@layers_index=%d", inner), @P, prim, uv, chf("max_depth"));
    if (prim < 0) continue;
    // Past the edge, the nearest point is on the rim and the offset to it runs
    // along the cloth rather than through it.
    vector offset = @P - primuv(1, "P", prim, uv);
    if (dist < chf("eps") || abs(dot(offset, prim_normal(1, prim, uv))) >= 0.8 * dist) {
        f@layers_tuck = 1.0;
        return;
    }
}
"""

MEASURE = """
// A surface of another layer, turned to face away from the body.
vector facing_out(vector at; int prim; vector uv) {
    vector up = prim_normal(1, prim, uv.x, uv.y);
    int bprim;
    vector buv;
    xyzdist(2, at, bprim, buv);
    if (dot(up, at - primuv(2, "P", bprim, buv)) < 0.0) up = -up;
    return up;
}

// Walk a ray through one layer, counting the surfaces that face along it
// (sense 1: ones the start is underneath) or against it (sense -1: ones it
// is above). With tucked set, only where that layer is tucked in counts:
// an outer layer is only to be gone over there. Returns the distance to the
// last of them, or with first set to the first; -1 when there is none.
float underneath(string layer; vector from; vector dir; float reach;
                 float eps; int first; float sense; int tucked) {
    float found = -1.0;
    float travelled = eps;
    for (int step = 0; step < 32; step++) {
        float left = reach - travelled;
        if (left <= 0.0) break;
        vector hit, uvw;
        int prim = intersect(1, layer, from + dir * travelled, dir * left,
                             hit, uvw);
        if (prim < 0) break;
        float t = distance(from, hit);
        int counts = !tucked || primuv(1, "layers_tuck", prim, uvw) >= 0.5;
        if (counts && sense * dot(facing_out(hit, prim, uvw), dir) > 0.0) {
            found = t;
            if (first) break;
        }
        travelled = t + eps;
    }
    return found;
}

int me = chi("layer");
float gap = chf("gap");
float reach = chf("max_depth");
float eps = chf("eps");

// 0 clear, 1 behind another layer, 2 in front but closer than the gap.
i@layers_state = 0;
i@layers_own = me;
f@layers_s = 1e9;
v@layers_fix = {0, 0, 0};

// Out, for this point: its own normal, turned away from the body.
vector out = v@layers_N;
if (length(out) < 1e-6) return;
out = normalize(out);
int bprim;
vector buv;
xyzdist(2, @P, bprim, buv);
if (dot(out, @P - primuv(2, "P", bprim, buv)) < 0.0) out = -out;

float need = 0.0;
for (int other = 1; other <= %(layers)d; other++) {
    if (other == me) continue;
    string layer = sprintf("@layers_index=%%d", other);

    // The outer of the two belongs outside, unless it is tucked in. That is
    // decided where the two meet, not by whichever of its points is nearest:
    // near the edge of a tuck, the shirt hanging loose above is not to be
    // climbed over just because the tucked part is close by.
    if (other < me && f@layers_tuck >= 0.5) continue;    // tucked under it here
    int tucked = other > me;                          // over it only where tucked

    // Every surface of that layer the ray out passes through on its way is
    // one this point is underneath -- a waistband lining as much as the
    // waistband -- so it goes past the last of them. Surfaces facing the
    // point, like a thigh beside a sleeve, say it is in front, and do not
    // count.
    float behind = underneath(layer, @P, out, reach, eps, 0, 1.0, tucked);
    vector lift = out;
    if (behind < 0.0) {
        // A ray can pass beside something narrow -- a belt loop -- so the
        // nearest point of that layer gets the last word. Only where this
        // point lies over it: past its edge the offset runs along the cloth.
        int prim;
        vector uv;
        float dist = xyzdist(1, layer, @P, prim, uv, reach);
        if (prim >= 0 && (!tucked || primuv(1, "layers_tuck", prim, uv) >= 0.5)) {
            vector at = primuv(1, "P", prim, uv);
            vector up = facing_out(at, prim, uv);
            float depth = -dot(@P - at, up);
            if (depth > eps && depth >= chf("over") * dist) {
                behind = depth;
                lift = up;
            }
        }
    }
    // Something narrow can come through the middle of a face with every
    // corner clear of it. Any edge that passes through the other layer is
    // such a crossing; how far that layer stands proud of the edge there is
    // how far this end of it has to rise. Each point takes the half of the
    // edge nearest it, so every edge is looked at once from each end.
    foreach (int next; neighbours(0, @ptnum)) {
        vector half = (vector(point(0, "P", next)) - @P) * 0.5;
        float along = 0.0;
        for (int step = 0; step < 4; step++) {
            vector hit, uvw;
            int prim = intersect(1, layer, @P + half * along, half * (1.0 - along),
                                 hit, uvw);
            if (prim < 0) break;
            along = min(1.0, distance(@P, hit) / max(length(half), 1e-9) + 0.01);
            if (tucked && primuv(1, "layers_tuck", prim, uvw) < 0.5) {
                if (along >= 1.0) break;
                continue;
            }
            // A single sheet standing out from the layer -- a belt loop --
            // has nothing above the hit to walk to, so its own points say
            // how far it stands above this one.
            float proud = underneath(layer, hit, out, reach, eps, 0, 1.0,
                                     tucked);
            if (proud >= 0.0) proud += dot(hit - @P, out);
            foreach (int near; pcfind(1, "P", hit, chf("near"), 64)) {
                if (point(1, "layers_owner", near) != other) continue;
                if (tucked && float(point(1, "layers_tuck", near)) < 0.5) continue;
                proud = max(proud, dot(vector(point(1, "P", near)) - @P, out));
            }
            if (proud > eps && proud > behind) {
                behind = proud;
                lift = out;
            }
            if (along >= 1.0) break;
        }
    }

    float amount = 0.0;
    int state = 0;
    float s = 1e9;
    if (behind >= 0.0) {
        amount = behind + gap;
        state = 1;
        s = -behind;
    } else if (gap > 0.0) {
        // In front: is that layer closer beneath it than the gap?
        float below = underneath(layer, @P, -out, gap, eps, 1, -1.0, tucked);
        if (below < 0.0) continue;
        amount = gap - below;
        state = 2;
        s = below;
    } else {
        continue;
    }
    f@layers_s = min(f@layers_s, s);
    if (amount > need) {
        need = amount;
        v@layers_fix = (state == 1 ? lift : out) * amount;
        i@layers_state = state;
    }
}
"""

APPLY = """
// Never further than Max Move from where the garment came in. Two layers
// that each belong on top somewhere -- either side of a tuck boundary that
// does not follow the waistband -- can lift each other pass after pass.
vector moved = @P + v@layers_fix - v@layers_rest;
float most = chf("max_move");
if (length(moved) > most) moved = normalize(moved) * most;
@P = v@layers_rest + moved;
v@layers_fix = {0, 0, 0};
"""

COUNT = """
// Over every layer: points behind a layer they belong outside, points in
// front but inside the gap, and how far behind the worst one is.
int n = npoints(0);
int behind = 0;
int close = 0;
float deepest = 0.0;
int by_layer[] = array(0, 0, 0, 0);
for (int i = 0; i < n; i++) {
    int state = point(0, "layers_state", i);
    if (state == 1) {
        behind += 1;
        deepest = max(deepest, -point(0, "layers_s", i));
        int layer = point(0, "layers_own", i);
        if (layer >= 1 && layer <= 4) by_layer[layer - 1] += 1;
    }
    close += state == 2;
}
"""

REPORT_BEFORE = COUNT + """
i@layers_behind_before = behind;
i@layers_close_before = close;
f@layers_deepest_before = deepest;
i[]@layers_behind_before_by_layer = by_layer;
"""

REPORT_AFTER = COUNT + """
int moved = 0;
float largest = 0.0;
float eps = chf("eps");
for (int i = 0; i < n; i++) {
    vector now = point(0, "P", i);
    vector was = point(1, "P", i);
    float move = length(now - was);
    if (move > eps) moved += 1;
    largest = max(largest, move);
}
i@layers_behind_after = behind;
i@layers_close_after = close;
f@layers_deepest_after = deepest;
i[]@layers_behind_after_by_layer = by_layer;
i@layers_moved = moved;
f@layers_max_move = largest;
i@layers_points = n;
i@layers_count = nuniqueval(0, "primitive", "layers_index");
f@layers_unit_scale = chf("unit_scale");
// Carried over from the first pass, so the report is one place.
i@layers_behind_before = detail(2, "layers_behind_before", 0);
i@layers_close_before = detail(2, "layers_close_before", 0);
f@layers_deepest_before = detail(2, "layers_deepest_before", 0);
i[]@layers_behind_before_by_layer = detail(2, "layers_behind_before_by_layer");
"""

DIAGNOSTICS = """
// Every output carries the whole report, so any one of them can be checked.
foreach (string name; split("layers_behind_before layers_behind_after layers_close_before "
                            "layers_close_after layers_moved layers_points layers_count")) {
    int value = detail(1, name, 0);
    setdetailattrib(0, name, value);
}
foreach (string name; split("layers_deepest_before layers_deepest_after layers_max_move "
                            "layers_unit_scale")) {
    float value = detail(1, name, 0);
    setdetailattrib(0, name, value);
}
i[]@layers_behind_before_by_layer = detail(1, "layers_behind_before_by_layer");
i[]@layers_behind_after_by_layer = detail(1, "layers_behind_after_by_layer");
"""

HIGHLIGHT = """
// Red: still behind a layer it belongs outside. Yellow: moved. Grey: untouched.
vector was = point(1, "P", @ptnum);
float move = length(@P - was);
if (i@layers_state == 1) {
    v@Cd = {1, 0, 0};
} else if (move > chf("eps")) {
    v@Cd = {1, 0.85, 0};
} else {
    v@Cd = {0.6, 0.6, 0.6};
}
"""

WORKING_POINT_ATTRIBS = ("layers_N layers_owner layers_rest layers_tuck layers_fix layers_state layers_s "
                         "layers_own")


def merge_all(container, name, sources):
    merge = container.createNode("merge", name)
    for index, source in enumerate(sources):
        merge.setInput(index, source)
    return merge


def measure_node(container, name, layer, source, reference, body):
    # The point's own normal says which way is out for it; the body only
    # turns it the right way round.
    normals = working_normals(container, "normals_%s" % name, source, "layers_N")
    measure = wrangle(container, name, MEASURE % {"layers": MAX_LAYERS}, 2,
                      normals, reference, body)
    spare_int(measure, "layer", layer)
    spare_float(measure, "gap", 'ch("../gap") * %s' % SCALE)
    spare_float(measure, "max_depth", 'ch("../max_depth") * %s' % SCALE)
    spare_float(measure, "eps", "0.02 * %s" % SCALE)
    # How much of the offset to the nearest point must run through the other
    # layer, rather than along it, for the point to count as over that layer.
    spare_float(measure, "over", "0.8")
    # How far round an edge crossing the other layer's points are read to
    # find how far it stands proud there.
    spare_float(measure, "near", "2 * %s" % SCALE)
    return measure


def build(container):
    """Wire the asset's guts. Expressions refer to the asset's parameters."""
    indirect = container.indirectInputs()
    body_in = indirect[0]

    # --- the body: units, and which way is out ----------------------------
    body = unpack_if_packed(container, "body", body_in, "layers")
    body = wrangle(container, "body_only", BODY_FILTER, 1, body)
    scale = wrangle(container, "unit_scale", UNIT_SCALE % {
        "prefix": "layers",
        "empty": '"No body on input 1: nothing there, or nothing matching Body "\n'
                 '          "Pattern \'%s\'. The body decides which way is out, so "\n'
                 '          "the layers cannot be ordered without it.", '
                 'chs("../body_pattern")'}, 0, body)

    # --- the garments, tagged with their place in the stack ---------------
    painted = []
    for layer in range(1, MAX_LAYERS + 1):
        name = "layer%d" % layer
        garment = unpack_if_packed(container, name, indirect[layer], "layers")
        nclass = wrangle(container, "%s_normal_class" % name,
                         NORMAL_CLASS % {"prefix": "layers"}, 0, garment)
        prims = wrangle(container, "%s_tag" % name, TAG_PRIMS, 1, nclass)
        spare_int(prims, "layer", layer)
        points = wrangle(container, "%s_tuck" % name, TAG_POINTS, 2, prims)
        spare_int(points, "layer", layer)
        wrangle(container, "%s_edge" % name, EDGE % {"prefix": "layers"}, 0, points)
        painted.append(points)

    # --- the tuck mask, carried on to the edge of the layer over it ---------
    everything = merge_all(container, "layers_painted", painted)
    tagged = []
    for layer, points in enumerate(painted, 1):
        snap = wrangle(container, "layer%d_snap_tuck" % layer, SNAP_TUCK, 2,
                       points, everything)
        spare_int(snap, "layer", layer)
        spare_float(snap, "snap", 'ch("../tuck_snap") * %s' % SCALE)
        spare_float(snap, "max_depth", 'ch("../max_depth") * %s' % SCALE)
        spare_float(snap, "eps", "0.02 * %s" % SCALE)
        tagged.append(snap)

    # --- the passes ---------------------------------------------------------
    streams = list(tagged)
    for index in range(1, MAX_PASSES + 1):
        # Every layer is measured against where the others stood at the end
        # of the last pass.
        reference = merge_all(container, "layers_%d" % index, streams)
        moved = []
        measures = []
        for layer in range(1, MAX_LAYERS + 1):
            name = "layer%d_%d" % (layer, index)
            measure = measure_node(container, "measure_%s" % name, layer,
                                   streams[layer - 1], reference, scale)
            measures.append(measure)
            spread = spread_push(container, name, measure, "layers_fix",
                                 blur_steps(
                                     'ch("../smoothing") * %s' % SCALE,
                                     'detail("../layer%d_edge", "layers_edge", 0)' % layer),
                                 SCALE)
            apply_fix = wrangle(container, "apply_%s" % name, APPLY, 2, spread)
            spare_float(apply_fix, "max_move", 'ch("../max_move") * %s' % SCALE)
            if index == 1:
                moved.append(apply_fix)
                continue
            # Passes past the requested count are switched around, so they
            # cost nothing: a switch only cooks the input it selects.
            gate = container.createNode("switch", "pass_%s" % name)
            gate.setInput(0, streams[layer - 1])
            gate.setInput(1, apply_fix)
            gate.parm("input").setExpression('ch("../passes") >= %d' % index,
                                             hou.exprLanguage.Hscript)
            moved.append(gate)
        if index == 1:
            report_before = wrangle(
                container, "report_before", REPORT_BEFORE, 0,
                merge_all(container, "measured_1", measures))
        streams = moved

    # --- verification: measured again, moving nothing ----------------------
    reference = merge_all(container, "layers_final", streams)
    finals = [measure_node(container, "final_measure_layer%d" % layer, layer,
                           streams[layer - 1], reference, scale)
              for layer in range(1, MAX_LAYERS + 1)]
    report_after = wrangle(container, "report_after", REPORT_AFTER, 0,
                           merge_all(container, "measured_final", finals),
                           merge_all(container, "layers_before", tagged))
    spare_float(report_after, "eps", "0.01 * %s" % SCALE)
    spare_float(report_after, "unit_scale", SCALE)
    report_after.setInput(2, report_before)

    # Every output reads the report through the guards, so they cook whichever
    # output is used.
    after = 'detail("../report_after", "%s", 0)'
    messages = (
        ("warn", "%s == 0" % (after % "layers_count"),
         "No garments are wired. Inputs 2 to 5 take the garments, from the "
         "inside out."),
        ("warn", "%s > 0" % (after % "layers_behind_after"),
         "`%s` point(s) are still behind a layer they belong outside. Raise "
         "Passes or Max Depth, or lower Smoothing."
         % (after % "layers_behind_after")),
    )
    guards = raise_messages(container, report_after, messages)

    # --- delivery: one output per garment -----------------------------------
    for layer in range(1, MAX_LAYERS + 1):
        name = "layer%d" % layer
        final = finals[layer - 1]
        colour = wrangle(container, "highlight_%s" % name, HIGHLIGHT, 2,
                         final, tagged[layer - 1])
        spare_float(colour, "eps", "0.01 * %s" % SCALE)
        show = container.createNode("switch", "show_highlight_%s" % name)
        show.setInput(0, final)
        show.setInput(1, colour)
        show.parm("input").setExpression('ch("../highlight")',
                                         hou.exprLanguage.Hscript)

        normals = rebuild_normals(container, show, "%s_normal_class" % name,
                                  "layers", "_%s" % name)

        tidy = container.createNode("attribdelete", "tidy_%s" % name)
        tidy.setFirstInput(normals)
        tidy.parm("ptdel").set(WORKING_POINT_ATTRIBS)
        tidy.parm("primdel").set("layers_index")
        tidy.parm("dtldel").set("layers_*")

        # Wired to the guards either way, so warnings show without diagnostics.
        report = wrangle(container, "diagnostics_%s" % name, DIAGNOSTICS, 0,
                         tidy, guards)
        bare = container.createNode("attribdelete", "no_diagnostics_%s" % name)
        bare.setFirstInput(report)
        bare.parm("dtldel").set("layers_*")
        report = switch(container, "report_%s" % name, 'ch("../keep_diagnostics")',
                        bare, report)

        finish(container, report, layer - 1)


def interface():
    """The parameters, in the order they get dialled in."""
    folders = []

    polish = tab("repair_folder", "Repair")
    polish.addParmTemplate(units_menu())
    polish.addParmTemplate(hou.StringParmTemplate(
        "body_pattern", "Body Pattern", 1, default_value=("*",),
        help="Path patterns, space separated, picking the body out of input "
             "1. Only the body: a belt or anything else worn over the "
             "clothes would turn the garments under it inside out. A mesh "
             "without a path attribute is taken whole. Matching nothing is "
             "an error."))
    polish.addParmTemplate(hou.FloatParmTemplate(
        "gap", "Gap (cm)", 1, default_value=(0.2,), min=0.0, max=2.0,
        help="How far outside the layer beneath a garment ends up. Points "
             "in front but closer than this are lifted too."))
    polish.addParmTemplate(hou.FloatParmTemplate(
        "max_depth", "Max Depth (cm)", 1, default_value=(3.0,),
        min=0.5, max=10.0,
        help="How far behind another layer a point is still taken as having "
             "come through it. Further than this, the two are treated as "
             "unrelated cloth and left alone."))
    polish.addParmTemplate(hou.FloatParmTemplate(
        "max_move", "Max Move (cm)", 1, default_value=(2.0,),
        min=0.1, max=10.0,
        help="The furthest any point may end up from where it came in. A "
             "guard: two layers that each belong on top somewhere -- either "
             "side of a Tuck Mask that does not end at the waistband -- can "
             "lift each other pass after pass."))
    polish.addParmTemplate(hou.IntParmTemplate(
        "passes", "Passes", 1, default_value=(6,), min=1, max=MAX_PASSES,
        min_is_strict=True, max_is_strict=True,
        help="Each pass measures again from the corrected layers. Blurring "
             "pulls the deepest points short, so one pass never finishes. "
             "With three or more layers use 8: the outer ones can only settle "
             "once the ones beneath have."))
    polish.addParmTemplate(smoothing_parm(
        "How far the lift spreads into the cloth around it. Too little "
        "leaves a crease."))
    polish.addParmTemplate(hou.StringParmTemplate(
        "tuck_mask", "Tuck Mask", 1, default_value=("tucked",),
        help="A float point attribute or point group on a garment. Where it "
             "is set (over 0.5), that garment is tucked under the layers "
             "inside it, and they are lifted over it instead: the part of a "
             "shirt that goes inside the pants."))
    polish.addParmTemplate(hou.FloatParmTemplate(
        "tuck_snap", "Snap Tuck to Edge (cm)", 1, default_value=(2.0,),
        min=0.0, max=10.0,
        help="Carries the Tuck Mask on to the edge of the layer over it when "
             "it was painted this much short. A tuck that stops out on the "
             "fabric leaves the two layers crossing there. 0 uses the mask "
             "exactly as painted."))
    polish.addParmTemplate(hem_parm())
    folders.append(polish)

    output = tab("output_folder", "Output")
    output.addParmTemplate(hou.ToggleParmTemplate(
        "keep_diagnostics", "Keep Diagnostics", 1,
        help="Detail attributes on every output: layers_behind_before/after "
             "(and _by_layer), layers_close_before/after, "
             "layers_deepest_before/after, layers_moved, layers_max_move, layers_count, "
             "layers_unit_scale."))
    output.addParmTemplate(hou.ToggleParmTemplate(
        "highlight", "Highlight Points", 0,
        help="Colours each garment: red still behind a layer it belongs "
             "outside, yellow moved, grey untouched. Overwrites Cd -- for "
             "review."))
    folders.append(output)

    notes = tab("notes_folder", "Notes")
    notes.addParmTemplate(hou.LabelParmTemplate(
        "notes", "",
        column_labels=(
            "Input 1: the body. Inputs 2-5: garments, inside out.",
            "Output N is the garment from input N+1.",
            "",
            "Put it after Repair Cloth on Body: the body comes first.",
            "",
            "Only the layer that belongs on top moves, and only outward.",
            "Each frame is fixed on its own; v is left as it came in.",
        )))
    folders.append(notes)

    return folders


HELP = """= Repair Cloth Layers =

\"\"\"Pushes each garment back outside the garments it is worn over.\"\"\"

The proxy sim keeps the layers apart; the hi-res deformed onto it does not.
Where an inner garment comes through an outer one, the outer one is lifted
over it, by the Gap. The inner garment never moves, and nothing moves inward.

@inputs

Body:
    The body, or the whole collider: Body Pattern picks the body out of it by
    path. It never moves; it decides which way is out.

Layer 1 - 4:
    The garments, from the inside out: pants before the T-shirt.

@outputs

Layer 1 - 4:
    Each garment, corrected, in the order it came in.

@parameters

Gap:
    How far outside the layer beneath a garment ends up.

Max Depth:
    How far behind another layer a point can be and still count as having
    come through it.

Tuck Mask:
    Where a garment carries this attribute or group, it is tucked under the
    layers inside it, and they are lifted over it instead.

Snap Tuck to Edge:
    A mask painted a little short is carried on to the waistband.

Keep Hems Together:
    Cloth this close to other cloth of the same garment moves with it.

== Diagnostics ==

Detail attributes on every output: `layers_behind_before`, `layers_behind_after`,
`layers_behind_before_by_layer`, `layers_behind_after_by_layer`, `layers_close_before`,
`layers_close_after`, `layers_deepest_before`, `layers_deepest_after`, `layers_moved`,
`layers_max_move`, `layers_count`, `layers_unit_scale`.
"""
