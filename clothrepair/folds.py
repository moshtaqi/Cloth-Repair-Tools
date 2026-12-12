"""Add Cloth Folds: wrinkles where simulated cloth has more material than space.

What carries the result:

* **Folds come from compression.** Cloth wrinkles where it has been squeezed
  shorter than it was made. Each point's surroundings are compared against a
  reference shape, so folds appear and flatten with the motion instead of
  sitting there permanently.
* **Compression is a tensor, not an edge.** Fitting one stretch to all the
  neighbours finds the direction the cloth is really squeezed in, whichever way
  its polygons run. Sheared cloth keeps every edge its full length and shortens
  across the diagonal; measured along edges alone, it would never fold.
* **Folds are as deep as the lost length needs.** A wave of width L that takes
  up a compression c is L / pi * sqrt(c) high. Height scales that, so the same
  setting suits a faint squeeze and a hard one.
* **The pattern belongs to the cloth.** It is a sum of small wave packets
  scattered through the reference shape, each oriented by the compression. No
  packet knows how far it is from the world's origin, so a slow turn in the
  compression turns the folds rather than sliding them.
"""

from __future__ import annotations

import hou

from .common import (NORMAL_CLASS, UNIT_SCALE, finish, hscript, raise_messages,
                     rebuild_normals, spare_float, switch, tab, units_menu,
                     unpack_if_packed, working_normals, wrangle)

NAME = "add_cloth_folds"
LABEL = "Add Cloth Folds"
MIN_INPUTS = 1
INPUTS = ("Cloth", "Reference Shape (optional)")
OUTPUTS = ("Cloth",)

SCALE = 'detail("../unit_scale", "folds_unit_scale", 0)'

# --- the network -----------------------------------------------------------

REFERENCE_CHECK = """
// 1: usable. 0: the point counts differ, so nothing can be compared.
i@folds_reference = npoints(0) == npoints(1);
i@folds_reference_points = npoints(1);
// How long the mesh's edges are, over a sample: a fold needs several of them.
int n = npoints(0);
float total = 0.0;
int counted = 0;
for (int i = 0; i < n; i += max(1, n / 500)) {
    vector at = point(0, "P", i);
    foreach (int other; neighbours(0, i)) {
        total += distance(at, point(0, "P", other));
        counted += 1;
    }
}
f@folds_edge = counted > 0 ? total / counted : 0.0;
"""

CARRY = """
// With no usable reference the cloth is compared with itself, which folds
// nothing. Better a no-op than folds driven by nonsense.
int usable = detail(2, "folds_reference", 0);
v@folds_rest = usable ? vector(point(1, "P", @ptnum)) : @P;
v@folds_rest_N = usable ? vector(point(1, "folds_rest_N", @ptnum)) : {0, 1, 0};
"""

COMPRESSION = """
// Find the stretch that best explains how every neighbour's distance has
// changed: |now|^2 = x*C*x, for a symmetric 2x2 C in the plane of the cloth.
// Working from lengths rather than positions means bending the cloth, which
// shortens nothing, reads as nothing. The neighbours include the far corners
// of the faces around the point: along the edges of a quad mesh there are only
// two directions, and a 2x2 needs three.
v@folds_diag = {0, 0, 0};
v@folds_off = {0, 0, 0};
f@folds_compression = 0.0;

int around[];
foreach (int prim; pointprims(0, @ptnum)) {
    foreach (int other; primpoints(0, prim)) {
        if (other != @ptnum && find(around, other) < 0) append(around, other);
    }
}
if (len(around) < 3) return;

vector up = normalize(v@folds_rest_N);
vector across = normalize(cross(up, abs(up.y) < 0.9 ? {0, 1, 0} : {1, 0, 0}));
vector along = cross(up, across);

// Sizes are taken against the mean, so the fit reads the same in centimetres
// and in metres.
float size = 0.0;
foreach (int other; around) size += distance(v@folds_rest, vector(point(0, "folds_rest", other)));
size /= len(around);
if (size <= 0.0) return;

matrix3 normal_matrix = 0;
vector right = {0, 0, 0};
foreach (int other; around) {
    vector was = vector(point(0, "folds_rest", other)) - v@folds_rest;
    float length_was = length(was) / size;
    vector2 flat = set(dot(was, across), dot(was, along));
    if (length(flat) < 1e-9) continue;
    flat = normalize(flat) * length_was;
    float length_now = distance(@P, vector(point(0, "P", other))) / size;
    vector row = set(flat.x * flat.x, 2.0 * flat.x * flat.y, flat.y * flat.y);
    normal_matrix += outerproduct(row, row);
    right += row * length_now * length_now;
}
if (abs(determinant(normal_matrix)) < 1e-9) return;
vector fit = right * invert(normal_matrix);
// No stretch explains a crumpled sliver, and the fit says so by going below
// zero. That is a bad reading, not cloth that has shrunk away.
if (fit.x * fit.z - fit.y * fit.y <= 0.0 || fit.x <= 0.0) return;

// The two principal stretches, and how far below 1 each is.
float middle = 0.5 * (fit.x + fit.z);
float spread = sqrt(0.25 * (fit.x - fit.z) * (fit.x - fit.z) + fit.y * fit.y);
float angle = 0.5 * atan2(2.0 * fit.y, fit.x - fit.z);
float stretch[] = array(middle - spread, middle + spread);
float turn[] = array(angle + M_PI * 0.5, angle);
matrix3 squeeze = 0;
for (int i = 0; i < 2; i++) {
    float lost = 1.0 - sqrt(max(stretch[i], 0.0));
    // Below half a percent is the solver's noise, not cloth giving way.
    if (lost <= 0.005) continue;
    // Past this, cloth has piled up rather than folded.
    lost = min(lost, 0.25);
    vector dir = across * cos(turn[i]) + along * sin(turn[i]);
    squeeze += outerproduct(dir, dir) * lost;
    f@folds_compression = max(f@folds_compression, lost);
}
// Carried as a tensor because it is about to be blurred: a direction has two
// opposite arrows, and averaging arrows cancels them out.
v@folds_diag = set(squeeze.xx, squeeze.yy, squeeze.zz);
v@folds_off = set(squeeze.xy, squeeze.xz, squeeze.yz);
"""

HEM = """
// The two walls of a hem face opposite ways a few millimetres apart. Lifting
// each along its own normal would push them through each other, and a hem is
// stitched flat anyway.
i@folds_hem = 0;
vector up = normalize(v@folds_rest_N);
foreach (int other; pcfind(0, "folds_rest", v@folds_rest, chf("hem"), 60)) {
    if (dot(up, normalize(vector(point(0, "folds_rest_N", other)))) < -0.3) {
        i@folds_hem = 1;
        break;
    }
}
"""

HOLD = """
// Folds die away towards a hem over half a fold's width.
if (chf("hem") <= 0.0) return;
int at = i@folds_hem ? @ptnum : nearpoint(0, "@folds_hem==1", @P, chf("width"));
if (at >= 0) f@folds_height *= smooth(0.0, chf("width") * 0.5, distance(@P, vector(point(0, "P", at))));
"""

FOLD = """
// A sum of wave packets scattered through the reference shape, one to a cell.
// Each is a cosine about its own centre, so reversing `dir` changes nothing,
// and it fades out at `radius`, so nothing depends on where the origin is.
float packets(vector at; vector dir; float width; float radius; int seed) {
    vector cell = floor(at / radius);
    float total = 0.0;
    float weight = 0.0;
    for (int x = -1; x <= 1; x++)
    for (int y = -1; y <= 1; y++)
    for (int z = -1; z <= 1; z++) {
        vector here = cell + set(x, y, z);
        vector4 r = random(set(here.x, here.y, here.z, seed));
        vector from = at - (here + set(r.x, r.y, r.z)) * radius;
        float falloff = 1.0 - length2(from) / (radius * radius);
        if (falloff <= 0.0) continue;
        falloff *= falloff;
        total += falloff * (r.w < 0.5 ? -1.0 : 1.0) * cos(2.0 * M_PI * dot(from, dir) / width);
        weight += falloff * falloff;
    }
    // As strong on average as a plain wave of height 1, however many packets
    // overlap here.
    return weight > 1e-9 ? total / sqrt(weight) * min(1.0, sqrt(weight) * 2.0) : 0.0;
}

f@folds_height = 0.0;
vector d = v@folds_diag, o = v@folds_off;
if (d.x + d.y + d.z <= 0.0) return;
matrix3 squeeze = set(d.x, o.x, o.y, o.x, d.y, o.z, o.y, o.z, d.z);
vector lost;
matrix3 axes = diagonalizesymmetric(squeeze, lost);

float width = chf("width");
float onset = chf("onset");
float radius = width * lerp(4.0, 1.25, clamp(chf("irregularity"), 0.0, 1.0));
int seed = chi("../seed");

// Fine folds need edges to hold them. They fade out where the mesh is too
// coarse rather than turning into noise.
float finer = width / max(chf("fine_ratio"), 1.0);
float fine = chf("fine") * smooth(2.5, 5.0, finer / max(chf("edge"), 1e-9));

// One set of folds for each direction the cloth is squeezed in.
float height = 0.0;
for (int i = 0; i < 3; i++) {
    float amount = getcomp(lost, i);
    if (amount <= onset) continue;
    // Faded in over a band, so a fold grows out of the cloth rather than
    // switching on.
    float depth = width / M_PI * sqrt(amount) * smooth(onset, onset + max(chf("softness"), 1e-5), amount);
    vector dir = normalize(set(getcomp(axes, i, 0), getcomp(axes, i, 1), getcomp(axes, i, 2)));
    float wave = packets(v@folds_rest, dir, width, radius, seed);
    if (fine > 0.0) wave += fine * packets(v@folds_rest, dir, finer, radius / chf("fine_ratio"), seed + 1);
    height += depth * wave;
}
height *= chf("height");
float limit = chf("limit");
if (limit > 0.0) height = clamp(height, -limit, limit);
f@folds_height = height;
"""

APPLY = """
@P += normalize(v@folds_N) * f@folds_height;
"""

CROSSED = """
// Where an edge now passes through the cloth somewhere else, and did not
// before, the fold is too deep for the turn the cloth makes there.
int through(int input; vector from; vector to; int a; int b) {
    vector hits[], uvs[];
    int prims[];
    intersect_all(input, from, to - from, hits, prims, uvs, 1e-5, -1);
    foreach (int prim; prims) {
        if (prim < 0) continue;
        int corners[] = primpoints(input, prim);
        if (find(corners, a) < 0 && find(corners, b) < 0) return 1;
    }
    return 0;
}
f@folds_withdraw = 0.0;
foreach (int other; neighbours(0, @ptnum)) {
    if (!through(0, @P, point(0, "P", other), @ptnum, other)) continue;
    if (through(1, point(1, "P", @ptnum), point(1, "P", other), @ptnum, other)) continue;
    f@folds_withdraw = 1.0;
    break;
}
"""

WITHDRAW = """
// The fold goes back down there, and eases in again around it.
f@folds_height = point(1, "folds_height", @ptnum) * (1.0 - clamp(6.0 * f@folds_withdraw, 0.0, 1.0));
@P = point(1, "P", @ptnum);
"""

REPORT = """
int n = npoints(0);
int folded = 0;
float highest = 0.0, most = 0.0;
for (int i = 0; i < n; i++) {
    float height = abs(float(point(0, "folds_height", i)));
    folded += height > 1e-3 * chf("unit_scale");
    highest = max(highest, height);
    most = max(most, point(0, "folds_compression", i));
}
i@folds_folded = folded;
i@folds_points = n;
f@folds_max_height = highest;
f@folds_max_compression = most;
f@folds_unit_scale = chf("unit_scale");
"""

SHOW = """
// White is uncompressed; full red has lost a tenth of its length.
v@Cd = lerp({0.75, 0.75, 0.75}, {0.8, 0.05, 0.02}, clamp(f@folds_compression * 10.0, 0.0, 1.0));
"""

WORKING_POINT_ATTRIBS = ("folds_rest folds_rest_N folds_N folds_diag folds_off folds_hem "
                         "folds_withdraw")
KEPT_POINT_ATTRIBS = "folds_compression folds_height"


def build(container):
    """Wire the asset's guts. Expressions refer to the asset's parameters."""
    cloth_in, reference_in = container.indirectInputs()[:2]

    cloth = unpack_if_packed(container, "cloth", cloth_in, "folds")
    nclass = wrangle(container, "normal_class", NORMAL_CLASS % {"prefix": "folds"}, 0, cloth)
    scale = wrangle(container, "unit_scale",
                    UNIT_SCALE % {"prefix": "folds", "empty": '"Input 1 has no cloth."'},
                    0, nclass)

    # A second input is the better reference when one exists with matching
    # points, but a setup that subdivides before solving leaves none. A frame
    # of the cloth itself always matches.
    held = container.createNode("timeshift", "reference_frame")
    held.setFirstInput(cloth)
    held.parm("frame").deleteAllKeyframes()
    hscript(held.parm("frame"), 'ch("../reference_frame")')
    given = unpack_if_packed(container, "reference", reference_in, "folds")
    pick = switch(container, "reference_source", 'ch("../reference_source")', held, given)

    check = wrangle(container, "reference_check", REFERENCE_CHECK, 0, scale, pick)
    rest = working_normals(container, "reference_normals", pick, "folds_rest_N")
    carry = wrangle(container, "carry_reference", CARRY, 2, scale, rest, check)
    normals = working_normals(container, "cloth_normals", carry, "folds_N")

    compression = wrangle(container, "measure_compression", COMPRESSION, 2, normals)
    spread = container.createNode("attribblur", "spread_compression")
    spread.setFirstInput(compression)
    spread.parm("attributes").set("folds_diag folds_off folds_compression")
    hscript(spread.parm("iterations"), 'ch("../compression_blur")')

    fold = wrangle(container, "fold", FOLD, 2, spread)
    for name, expression in (
            ("width", 'ch("../fold_width") * %s' % SCALE),
            ("height", 'ch("../height")'),
            ("onset", 'ch("../onset") / 100'),
            ("softness", 'ch("../onset_softness") / 100'),
            ("irregularity", 'ch("../irregularity")'),
            ("fine", 'ch("../fine_detail")'),
            ("fine_ratio", 'ch("../fine_ratio")'),
            ("limit", 'ch("../max_height") * %s' % SCALE),
            ("edge", 'detail("../reference_check", "folds_edge", 0)')):
        spare_float(fold, name, expression)

    # The height is softened, not the cloth: cloth that does not fold comes out
    # exactly as it went in.
    soften = container.createNode("attribblur", "soften_folds")
    soften.setFirstInput(fold)
    soften.parm("attributes").set("folds_height")
    hscript(soften.parm("iterations"), 'ch("../soften")')
    hem = wrangle(container, "find_hems", HEM, 2, soften)
    spare_float(hem, "hem", 'ch("../hem") * %s' % SCALE)
    hold = wrangle(container, "hold_hems", HOLD, 2, hem)
    spare_float(hold, "hem", 'ch("../hem") * %s' % SCALE)
    spare_float(hold, "width", 'ch("../fold_width") * %s' % SCALE)
    flat, apply_folds = hold, wrangle(container, "apply_folds", APPLY, 2, hold)
    for attempt in (1, 2):
        crossed = wrangle(container, "crossed_%d" % attempt, CROSSED, 2, apply_folds, flat)
        ease = container.createNode("attribblur", "ease_%d" % attempt)
        ease.setFirstInput(crossed)
        ease.parm("attributes").set("folds_withdraw")
        ease.parm("iterations").set(8)
        flat = wrangle(container, "withdraw_%d" % attempt, WITHDRAW, 2, ease, flat)
        apply_folds = wrangle(container, "apply_again_%d" % attempt, APPLY, 2, flat)

    report = wrangle(container, "report", REPORT, 0, apply_folds)
    spare_float(report, "unit_scale", SCALE)
    show = switch(container, "show_compression", 'ch("../show_compression")', report,
                  wrangle(container, "colour", SHOW, 2, report))
    rebuilt = rebuild_normals(container, show, "normal_class", "folds")

    tidy = container.createNode("attribdelete", "tidy")
    tidy.setFirstInput(rebuilt)
    hscript(tidy.parm("ptdel"), 'ifs(ch("../keep_attributes"), "%s", "%s %s")'
            % (WORKING_POINT_ATTRIBS, WORKING_POINT_ATTRIBS, KEPT_POINT_ATTRIBS))
    hscript(tidy.parm("dtldel"),
            'ifs(ch("../keep_diagnostics"), "folds_nclass folds_packed", "folds_*")')

    def checked(name):
        return 'detail("../reference_check", "%s", 0)' % name

    finish(container, raise_messages(container, tidy, (
        ("warn", "%s == 0" % checked("folds_reference"),
         "The reference has `%s` points and the cloth has a different number, "
         "so they cannot be compared and nothing is folded. Set Compare "
         "Against to a frame of the cloth, or wire a reference with the same "
         "points." % checked("folds_reference_points")),
        ("warn", "%s > 0 && ch(\"../fold_width\") * %s < 4 * %s"
         % (checked("folds_edge"), SCALE, checked("folds_edge")),
         "Fold Width is under four edges of this mesh, too few to draw a fold "
         "with. Widen the folds or subdivide the cloth first."),
    )))


def interface():
    """The parameters, in the order they get dialled in."""
    number, whole, toggle = hou.FloatParmTemplate, hou.IntParmTemplate, hou.ToggleParmTemplate
    return [
        tab("folds_folder", "Folds",
            units_menu(),
            number("fold_width", "Fold Width (cm)", 1, (4.0,), 0.5, 20.0,
                   help="From one ridge to the next. Heavy cloth folds wide, thin cloth narrow."),
            number("height", "Height", 1, (1.0,), 0.0, 2.0,
                   help="1 makes folds as high as the length lost to compression needs. "
                        "Less is subtler, more is stylised."),
            number("max_height", "Max Height (cm)", 1, (0.0,), 0.0, 5.0,
                   help="No point moves further than this. 0 is no limit."),
            number("irregularity", "Irregularity", 1, (0.5,), 0.0, 1.0,
                   help="How soon one run of folds gives way to another. Low gives "
                        "long parallel folds, high gives short broken ones."),
            number("fine_detail", "Fine Detail", 1, (0.15,), 0.0, 1.0,
                   help="A second, narrower set of folds over the first. It fades out "
                        "where the mesh is too coarse to hold it."),
            number("fine_ratio", "Fine Detail Ratio", 1, (3.0,), 1.5, 8.0,
                   help="How many times narrower the second set is."),
            whole("seed", "Seed", 1, (0,), 0, 100, help="A different arrangement of the same folds.")),
        tab("where_folder", "Where They Form",
            hou.MenuParmTemplate(
                "reference_source", "Compare Against", ("frame", "input"),
                ("A frame of the cloth", "Second input"), 0,
                help="The shape the cloth has when nothing squeezes it. The second "
                     "input needs the same points as the cloth."),
            number("reference_frame", "Reference Frame", 1, (1.0,), 1.0, 1000.0,
                   help="The frame of the cloth to treat as unsqueezed, usually the "
                        "first of the simulation."),
            number("onset", "Onset (% lost)", 1, (1.0,), 0.0, 20.0,
                   help="Cloth that has lost less of its length than this does not fold."),
            number("onset_softness", "Onset Softness (%)", 1, (4.0,), 0.1, 20.0,
                   help="How much further compression takes to bring folds in fully. Too "
                        "narrow and they pop on."),
            whole("compression_blur", "Compression Blur", 1, (4,), 0, 30,
                  help="Smooths the measurement into broad areas. Compression read off "
                       "single polygons is too noisy to fold on."),
            whole("soften", "Soften", 1, (1,), 0, 10,
                  help="Takes the edge off the folds. Cloth that does not fold is not touched."),
            number("hem", "Hold Hems (cm)", 1, (0.6,), 0.0, 3.0,
                   help="Cloth with another layer of itself this close, facing the other "
                        "way, is a hem and is held flat. 0 folds everything. Cloth modelled "
                        "with thickness all over is all hem: fold it before thickening.")),
        tab("output_folder", "Output",
            toggle("show_compression", "Show Compression", 0,
                   help="Colours the cloth by how much length it has lost, red at a "
                        "tenth. Overwrites Cd -- for review."),
            toggle("keep_attributes", "Keep Fold Attributes", 0,
                   help="Leaves folds_compression and folds_height on the points, for "
                        "shading or for driving something else."),
            toggle("keep_diagnostics", "Keep Diagnostics", 1,
                   help="Detail attributes: folds_folded, folds_points, folds_max_height, "
                        "folds_max_compression, folds_unit_scale.")),
    ]


HELP = """= Add Cloth Folds =

\"\"\"Adds folds where simulated cloth is squeezed, without simulating again.\"\"\"

Cloth wrinkles where it has more material than space. A coarse simulation is
squeezed in those places but has too few points to show it. This compares each
frame against a shape of the cloth at rest, finds where and in which direction
length has been lost, and raises folds across that direction, as high as the
lost length needs.

The pattern is laid out on the rest shape, so folds stay on the same threads as
the cloth moves.

Put it before [Repair Cloth on Body|Node:sop/clothrepair--repair_cloth_on_body]:
folds can push cloth into the body.

@inputs

Cloth:
    The simulated cloth. Subdivide it first if it is coarse: a fold needs at
    least four edges across it.

Reference Shape:
    Optional. The same garment, with the same points, unsqueezed. Without it, a
    frame of the cloth is used.

@parameters

Fold Width:
    From one ridge to the next, in centimetres.

Height:
    1 makes folds as high as the length lost to compression needs.

Irregularity:
    Low gives long parallel folds, high gives short broken ones.

Compare Against:
    What the cloth is compared with to find compression.

Onset:
    Cloth that has lost less of its length than this does not fold.

Hold Hems:
    Doubled cloth is held flat, and folds die away towards it.

== Diagnostics ==

Detail attributes: `folds_folded` (points moved), `folds_points`,
`folds_max_height`, `folds_max_compression`, `folds_unit_scale`. With Keep Fold
Attributes on, `folds_compression` and `folds_height` stay on the points.

== Known gaps ==

* A reference frame in which the cloth is already squeezed hides that squeeze.
* Where cloth is squeezed equally from every side, the folds have no one
  direction to follow and can turn from frame to frame.
* `v` is left as it came in.
"""
