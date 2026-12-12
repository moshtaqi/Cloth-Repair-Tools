"""What the four nodes share: wiring helpers and turning a network into an HDA."""

from __future__ import annotations

import os
import re

import hou

NAMESPACE = "clothrepair"
VERSION = "1.0"
MENU = "Cloth Repair"
ICONS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "icons")

PACKED = """
// Alembics load packed or unpacked depending on the reader. Unpacking is only
// done when needed: the Unpack SOP warns on every cook of plain geometry,
// which would bury the warnings that matter.
string kind = nprimitives(0) > 0 ? primintrinsic(0, "typename", 0) : "";
i@%(prefix)s_packed = startswith(kind, "Packed") || kind == "AlembicRef";
"""

NORMAL_CLASS = """
// Remember where the input kept its normals, so they are rebuilt the same way
// and a mesh without normals does not gain any.
i@%(prefix)s_nclass = hasvertexattrib(0, "N") ? 2 : (haspointattrib(0, "N") ? 1 : 0);
"""

BODY_FILTER = """
// Keep only the body. Shoes, belts and props sit outside the garment, and
// pushing cloth away from them would move cloth that is not in trouble. A body
// without paths is taken whole.
if (!hasprimattrib(0, "path")) return;
string patterns[] = split(chs("../body_pattern"));
string path = prim(0, "path", @primnum);
int keep = len(patterns) == 0;
foreach (string pattern; patterns) {
    if (match(pattern, path)) {
        keep = 1;
        break;
    }
}
if (!keep) removeprim(0, @primnum, 1);
"""

UNIT_SCALE = """
// Alembics are usually in centimetres, and Vellum setups usually solve at a
// hundredth of that. A body is ~180 cm tall, so anything under 10 units across
// is in metres. Measured over the points the polygons use: a blasted mesh
// keeps its unused points, and they would stretch its box.
if (nprimitives(0) == 0) {
    error(%(empty)s);
}
int nv = nvertices(0);
vector lo = set(1e30, 1e30, 1e30);
vector hi = -lo;
for (int i = 0; i < nv; i++) {
    vector p = point(0, "P", vertexpoint(0, i));
    lo = min(lo, p);
    hi = max(hi, p);
}
int mode = chi("../units");
float scale = 1.0;
if (mode == 2) {
    scale = 0.01;
} else if (mode == 0) {
    vector size = hi - lo;
    scale = max(size) < 10.0 ? 0.01 : 1.0;
}
f@%(prefix)s_unit_scale = scale;
"""


def hscript(parm, expression):
    parm.setExpression(expression, hou.exprLanguage.Hscript)


def wrangle(parent, name, snippet, run_over, *inputs):
    """An attribute wrangle. `run_over`: 0 detail, 1 primitive, 2 point."""
    node = parent.createNode("attribwrangle", name)
    for index, source in enumerate(inputs):
        if source is not None:
            node.setInput(index, source)
    node.parm("class").set(run_over)
    node.parm("snippet").set(snippet)
    return node


def spare_float(node, name, expression):
    group = node.parmTemplateGroup()
    group.append(hou.FloatParmTemplate(name, name, 1))
    node.setParmTemplateGroup(group)
    hscript(node.parm(name), expression)


def spare_int(node, name, value):
    group = node.parmTemplateGroup()
    group.append(hou.IntParmTemplate(name, name, 1))
    node.setParmTemplateGroup(group)
    node.parm(name).set(value)


def switch(parent, name, expression, *inputs):
    """A switch only cooks the input it selects, so the others cost nothing."""
    node = parent.createNode("switch", name)
    for index, source in enumerate(inputs):
        node.setInput(index, source)
    hscript(node.parm("input"), expression)
    return node


def unpack_if_packed(container, name, source, prefix):
    check = wrangle(container, "%s_packed" % name, PACKED % {"prefix": prefix}, 0, source)
    unpack = container.createNode("unpack", "unpack_%s" % name)
    unpack.setFirstInput(check)
    # The path is what picks the body out of a character.
    unpack.parm("transfer_attributes").set("path")
    return switch(container, "%s_geometry" % name,
                  'detail("../%s_packed", "%s_packed", 0)' % (name, prefix),
                  check, unpack)


def working_normals(container, name, source, attribute):
    """Point normals under their own name.

    The Normal SOP ignores the name and writes N unless the override is on.
    """
    node = container.createNode("normal", name)
    node.setFirstInput(source)
    node.parm("type").set(0)
    node.parm("overridenormal").set(1)
    node.parm("normalattrib").set(attribute)
    return node


EDGE = """
// How long this mesh's edges are, over a sample of them.
int n = npoints(0);
float total = 0.0;
int counted = 0;
for (int i = 0; i < n; i += max(1, n / 500)) {
    vector at = point(0, "P", i);
    foreach (int other; neighbours(0, i)) {
        total += distance(at, vector(point(0, "P", other)));
        counted += 1;
    }
}
f@%(prefix)s_edge = counted > 0 ? total / counted : 0.0;
"""


def blur_steps(distance, edge):
    """Blur iterations that reach `distance` on a mesh with edges this long.

    A blur's reach grows with the square root of its steps, so twice the points
    take four times as many. Counted in steps alone, a denser garment would be
    given a tighter, sharper correction.
    """
    return ("if(%s <= 0, 0, min(100, ceil(pow(%s / max(%s, 0.000001), 2))))"
            % (distance, distance, edge))


def easing_off(index):
    """What share of the smoothing pass `index` gets, as an expression.

    Blurring leaves the deepest points short, so it eases off pass by pass: the
    first moves the surface as a whole, the last moves what is still buried, by
    then a hair's breadth, exactly clear.
    """
    return ('if(ch("../passes") <= 1, 1, max(0, ch("../passes") - %d) / '
            '(ch("../passes") - 1))' % index)


def smoothing_parm(help_text):
    return hou.FloatParmTemplate("smoothing", "Smoothing (cm)", 1, (2.0,), 0.0, 10.0,
                                 help=help_text)


TOGETHER = """
// A hem is two walls of cloth a few millimetres apart, joined only round its
// edge. A push on one has to carry the other, or it goes through it. So every
// point takes the largest push found this close to it.
vector most = v@%(attribute)s;
foreach (int other; pcfind(0, "P", @P, chf("near"), 200)) {
    vector push = point(0, "%(attribute)s", other);
    if (length2(push) > length2(most)) most = push;
}
v@%(attribute)s = most;
"""

EVEN = """
// The blur runs along the cloth, so the two walls of a hem come out of it a
// little apart. Averaged across the gap, they move as one.
vector total = 0;
float weight = 0;
float near = chf("near");
foreach (int other; pcfind(0, "P", @P, near, 200)) {
    float w = 1.001 - distance(@P, vector(point(0, "P", other))) / near;
    total += w * vector(point(0, "%(attribute)s", other));
    weight += w;
}
if (weight > 0.0) v@%(attribute)s = total / weight;
"""


def spread_push(container, name, source, attribute, iterations, scale):
    """Spread a stored push into the cloth around it before it is applied."""
    together = wrangle(container, "together_%s" % name,
                       TOGETHER % {"attribute": attribute}, 2, source)
    blur = container.createNode("attribblur", "spread_%s" % name)
    blur.setFirstInput(together)
    blur.parm("attributes").set(attribute)
    hscript(blur.parm("iterations"), iterations)
    even = wrangle(container, "even_%s" % name, EVEN % {"attribute": attribute}, 2, blur)
    for node in (together, even):
        spare_float(node, "near", 'ch("../hem") * %s' % scale)
    return even


def hem_parm():
    return hou.FloatParmTemplate(
        "hem", "Keep Hems Together (cm)", 1, (0.8,), 0.01, 3.0,
        help="Cloth this close to other cloth of the same garment moves with "
             "it. A hem is two walls joined only at the edge, and pushing one "
             "without the other sends it through. Set it a little over the "
             "thickness of the thickest hem.")


def rebuild_normals(container, source, class_node, prefix, suffix=""):
    """Fresh normals in the class the input had them, or none if it had none."""
    built = []
    for kind, label in enumerate(("point", "vertex")):
        node = container.createNode("normal", "%s_normals%s" % (label, suffix))
        node.setFirstInput(source)
        node.parm("type").set(kind)
        built.append(node)
    return switch(container, "rebuild_normals%s" % suffix,
                  'detail("../%s", "%s_nclass", 0)' % (class_node, prefix),
                  source, *built)


def raise_messages(container, source, messages):
    """Warnings raised inside an asset stay inside it unless they come from a
    node listed in the asset's Message Nodes, so they are raised here."""
    guards = container.createNode("error", "guards")
    guards.setFirstInput(source)
    guards.parm("numerror").set(len(messages))
    for number, (severity, condition, text) in enumerate(messages, 1):
        guards.parm("severity%d" % number).set(severity)
        hscript(guards.parm("enable%d" % number), condition)
        guards.parm("errormsg%d" % number).set(text)
    return guards


def finish(container, source, index=0):
    output = container.createNode("output", "output_%d" % (index + 1))
    output.setFirstInput(source)
    output.parm("outputidx").set(index)
    if index == 0:
        output.setDisplayFlag(True)
        output.setRenderFlag(True)
    return output


def units_menu():
    return hou.MenuParmTemplate(
        "units", "Geometry Is In", ("auto", "cm", "m"),
        ("Auto (from its size)", "Centimetres", "Metres"), default_value=0,
        help="Every distance on this node is in centimetres and converted to "
             "the scene's units. Auto reads them from the size of the mesh: "
             "under 10 units across is metres.")


def tab(name, label, *templates):
    folder = hou.FolderParmTemplate(name, label, folder_type=hou.folderType.Tabs)
    for template in templates:
        folder.addParmTemplate(template)
    return folder


SHELF = """<?xml version="1.0" encoding="UTF-8"?>
<shelfDocument>
  <tool name="$HDA_DEFAULT_TOOL" label="$HDA_LABEL" icon="$HDA_ICON">
    <toolMenuContext name="viewer"><contextNetType>SOP</contextNetType></toolMenuContext>
    <toolMenuContext name="network"><contextOpType>$HDA_TABLE_AND_NAME</contextOpType></toolMenuContext>
    <toolSubmenu>%s</toolSubmenu>
    <script scriptType="python"><![CDATA[import soptoolutils

soptoolutils.genericTool(kwargs, '$HDA_NAME')]]></script>
  </tool>
</shelfDocument>
""" % MENU


def publish(module, install_dir):
    """Build one node's network and save it as an HDA. Returns its path."""
    path = os.path.join(install_dir, "%s_%s.hda" % (NAMESPACE, module.NAME)).replace("\\", "/")
    if os.path.exists(path):
        os.remove(path)
    inputs, outputs = module.INPUTS, module.OUTPUTS

    geo = hou.node("/obj").createNode("geo", "hda_build")
    container = geo.createNode("subnet", module.NAME)
    for child in container.children():
        child.destroy()

    # The asset and its parameters come first and the network is built inside:
    # a plain subnet stops at four inputs, and expressions need something to
    # refer to.
    asset = container.createDigitalAsset(
        name="%s::%s::%s" % (NAMESPACE, module.NAME, VERSION),
        hda_file_name=path, description=module.LABEL,
        min_num_inputs=module.MIN_INPUTS, max_num_inputs=len(inputs),
        ignore_external_references=True)
    asset.allowEditingOfContents()
    group = hou.ParmTemplateGroup()
    for folder in module.interface():
        group.append(folder)
    asset.setParmTemplateGroup(group)
    module.build(asset)
    asset.layoutChildren()

    definition = asset.type().definition()
    definition.setMaxNumOutputs(len(outputs))
    definition.updateFromNode(asset)
    definition.setParmTemplateGroup(asset.parmTemplateGroup())
    definition.addSection("Help", module.HELP)
    definition.addSection("MessageNodes", "guards")
    definition.addSection("Tools.shelf", SHELF)
    with open(os.path.join(ICONS, "%s.svg" % module.NAME), encoding="utf-8") as handle:
        definition.addSection("IconSVG", handle.read())
    definition.setIcon("opdef:/%s?IconSVG" % asset.type().nameWithCategory())

    # Input and output labels live only in the dialog script.
    script = definition.sections()["DialogScript"]
    text = re.sub(r"\s*(inputlabel|outputlabel)\s+\d+\s+\"[^\"]*\"", "", script.contents())
    labels = "".join('    inputlabel\t%d\t"%s"\n' % pair for pair in enumerate(inputs, 1))
    labels += "".join('    outputlabel\t%d\t"%s"\n' % pair for pair in enumerate(outputs, 1))
    script.setContents(text.replace("    help {", labels + "    help {", 1))

    geo.destroy()
    return path
