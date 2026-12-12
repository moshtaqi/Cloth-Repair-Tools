"""Run under hython:  hython -m unittest discover tests -v

Builds the nodes fresh into a temporary folder and runs them on plain shapes.
Results are graded by tests/shapes.py, never by the nodes' own reports, except
where the report itself is what is being tested.
"""

import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]

import hou  # noqa: E402

import build  # noqa: E402
from shapes import (attribs, capsule, crossings, folded, inside, moves, named,  # noqa: E402
                    place, positions, self_buried,
                    self_crossings, sop, tube, vex, winding)

FOLDER = tempfile.mkdtemp(prefix="clothrepair_")
for path in build.build_all(FOLDER):
    hou.hda.installFile(path)

NODES = {m.NAME: "%s::%s::%s" % ("clothrepair", m.NAME, "1.0") for m in build.MODULES}


class Case(unittest.TestCase):
    def setUp(self):
        hou.setFrame(1)
        self.g = hou.node("/obj").createNode("geo", "test")

    def tearDown(self):
        self.g.destroy()

    def node(self, name, *inputs, **parms):
        return sop(self.g, NODES[name], *inputs, **parms)

    def out(self, node, index):
        return sop(self.g, "null", (node, index))

    def detail(self, node, name, output=0):
        return node.geometry(output).attribValue(name)

    def assertQuiet(self, node):
        node.geometry()
        self.assertEqual((node.errors(), node.warnings()), ((), ()))


class Collider(Case):
    def crossed(self, apart=13, tilt=12):
        limb = capsule(self.g)
        return sop(self.g, "merge", limb, place(self.g, limb, t=(apart, 0, 0), r=(0, 0, tilt)))

    def test_pulls_crossing_parts_apart(self):
        body = self.crossed()
        fixed = self.node("repair_collider", body, max_depth=20)
        before, after = self_buried(body), self_buried(fixed)
        self.assertGreater(before, 1000)
        self.assertLess(after, before * 0.005)
        # Limbs 20 cm thick, 13 cm into each other: a few points fold.
        self.assertLess(folded(fixed), before * 0.01)
        self.assertEqual(self.detail(fixed, "isect_buried_before"), before)

    def test_leaves_the_gap(self):
        """Where two parts crossed, they end up apart, not just touching."""
        limb = capsule(self.g)
        for gap in (0.5, 1.5):
            body = sop(self.g, "merge", limb, place(self.g, limb, t=(16, 0, 0), r=(0, 0, 6)))
            fixed = self.node("repair_collider", body, gap=gap)
            apart = vex(self.g, fixed, """
                int half = npoints(0) / 2;
                int pr; vector uv;
                string other = sprintf("@primnum%s%d", @ptnum < half ? ">=" : "<", nprimitives(0) / 2);
                f@apart = xyzdist(0, other, @P, pr, uv);""")
            between = [d for d, w in zip(apart.geometry().pointFloatAttribValues("apart"), winding(body, body)) if w > 1.05]
            between.sort()
            print("\n    gap %.1f: %.2f at the closest, %.2f in the middle" % (gap, between[0], between[len(between) // 2]), end="")
            self.assertGreater(between[len(between) // 20], 0.7 * gap)
            self.assertLess(between[len(between) // 2], 1.5 * gap)

    def test_metres_and_centimetres_agree(self):
        body = self.crossed(15, 5)
        cm = self.node("repair_collider", body, max_depth=20)
        m = self.node("repair_collider", place(self.g, body, s=0.01), max_depth=20)
        a, b = positions(cm), [v * 100 for v in positions(m)]
        self.assertLess(max(moves(a, b)), 0.05)

    def test_clean_body_is_untouched(self):
        limb = capsule(self.g)
        body = sop(self.g, "merge", limb, place(self.g, limb, t=(40, 0, 0)))
        fixed = self.node("repair_collider", body)
        self.assertEqual(max(moves(positions(body), positions(fixed))), 0.0)
        self.assertQuiet(fixed)

    def test_sdf_detection_finds_fewer(self):
        """The reason winding number is the default."""
        body = self.crossed()
        sdf = self.node("repair_collider", body, max_depth=20, detect="sdf")
        self.assertLess(self.detail(sdf, "isect_buried_before"), 0.75 * self_buried(body))

    def test_warns_when_max_depth_is_too_short(self):
        fixed = self.node("repair_collider", self.crossed(), max_depth=3)
        fixed.geometry()
        self.assertTrue(any("Max Depth" in w for w in fixed.warnings()))

    def test_packed(self):
        body = self.crossed(15, 5)
        plain = self.node("repair_collider", body)
        packed = self.node("repair_collider", sop(self.g, "pack", body))
        self.assertEqual(positions(plain), positions(packed))


class OnBody(Case):
    def scene(self):
        body = named(self.g, capsule(self.g, 10, 60), "/rig/body")
        cloth = vex(self.g, tube(self.g, 10.6, -12, 12), """
            vector out = normalize(set(@P.x, 0, @P.z));
            @P -= out * 1.6 * smooth(0, 4, 4 - abs(@P.y + 2)) * smooth(-.2, 1, sin(atan2(@P.z, @P.x) * 3));""")
        return cloth, body

    def test_clears_the_body(self):
        cloth, body = self.scene()
        fixed = self.node("repair_cloth_on_body", cloth, body)
        self.assertGreater(inside(cloth, body), 500)
        self.assertEqual(inside(fixed, body), 0)
        self.assertQuiet(fixed)

    def test_leaves_distant_cloth_alone(self):
        cloth, body = self.scene()
        fixed = self.node("repair_cloth_on_body", cloth, body)
        moved = moves(positions(cloth), positions(fixed))
        heights = positions(cloth)[1::3]
        self.assertLess(max(m for m, y in zip(moved, heights) if y > 9), 1e-6)

    def test_body_without_a_path_is_taken_whole(self):
        cloth, _ = self.scene()
        bare = capsule(self.g, 10, 60)
        fixed = self.node("repair_cloth_on_body", cloth, bare, body_pattern="*skin*")
        self.assertEqual(inside(fixed, bare), 0)

    def test_pattern_matching_nothing_is_an_error(self):
        cloth, body = self.scene()
        fixed = self.node("repair_cloth_on_body", cloth, body, body_pattern="*skin*")
        with self.assertRaises(hou.OperationFailed):
            fixed.cook(force=True)
        self.assertIn("matched nothing", fixed.errors()[0])

    def test_pattern_picks_the_body_out_of_a_character(self):
        cloth, body = self.scene()
        boots = named(self.g, place(self.g, capsule(self.g, 12, 30), t=(0, 8, 0)), "/rig/boots")
        rig = sop(self.g, "merge", body, boots)
        alone = self.node("repair_cloth_on_body", cloth, body)
        for source in (rig, sop(self.g, "pack", rig, packbyname=1, nameattribute="path", transfer_attributes="path")):
            picked = self.node("repair_cloth_on_body", cloth, source, body_pattern="*/body")
            self.assertLess(max(moves(positions(alone), positions(picked))), 1e-3)

    def test_normals_come_back_as_they_were(self):
        cloth, body = self.scene()
        for kind, where in ((None, None), (0, "point"), (1, "vertex")):
            source = cloth if kind is None else sop(self.g, "normal", cloth, type=kind)
            found = attribs(self.node("repair_cloth_on_body", source, body))
            self.assertEqual([c for c in ("point", "vertex") if "N" in found[c]],
                             [where] if where else [])
            self.assertEqual([a for a in found["point"] if a.startswith("onbody")], [])

    def test_skin_through_the_middle_of_a_polygon(self):
        """Every corner is clear of the body, and the flat between them is not."""
        body = capsule(self.g, 10, 60)
        cloth = tube(self.g, 10.15, -8, 8, 12, 16)
        self.assertEqual(inside(cloth, body), 0)
        self.assertGreater(crossings(cloth, body), 20)
        self.assertEqual(crossings(self.node("repair_cloth_on_body", cloth, body), body), 0)

    def test_body_with_holes(self):
        """Eye sockets and an open mouth defeat a distance field."""
        cloth, body = self.scene()
        open_body = vex(self.g, body, "if (@P.y > 26) removeprim(0, @primnum, 1);", "prim")
        fixed = self.node("repair_cloth_on_body", cloth, open_body)
        self.assertEqual(inside(fixed, body), 0)

    def test_body_facing_inward(self):
        cloth, body = self.scene()
        fixed = self.node("repair_cloth_on_body", cloth, sop(self.g, "reverse", body))
        self.assertEqual(inside(fixed, body), 0)

    def test_cloth_too_deep_is_left_and_reported(self):
        cloth, body = self.scene()
        fixed = self.node("repair_cloth_on_body", cloth, body, max_depth=0.5)
        fixed.geometry()
        self.assertTrue(any("Max Depth" in w for w in fixed.warnings()))

    def test_warns_when_there_is_no_room(self):
        """Cloth between an arm and a chest that overlap has nowhere to go."""
        arm = place(self.g, capsule(self.g, 5, 50), t=(13, 0, 0))
        body = sop(self.g, "merge", capsule(self.g, 10, 60), arm)
        fixed = self.node("repair_cloth_on_body", tube(self.g, 10.1, -15, 15), body)
        fixed.geometry()
        self.assertTrue(any("no room" in w for w in fixed.warnings()))

    def test_sleeve_in_an_armpit(self):
        """The hard place: cloth squeezed between two surfaces at once."""
        arm = place(self.g, capsule(self.g, 5, 50), t=(15.2, 0, 0))
        body = sop(self.g, "merge", capsule(self.g, 10, 60), arm)
        sleeve = place(self.g, tube(self.g, 5.6, -15, 15), t=(14.6, 0, 0))
        fixed = self.node("repair_cloth_on_body", sleeve, body)
        before = inside(sleeve, body)
        self.assertGreater(before, 1500)
        self.assertLess(inside(fixed, body), before * 0.01)

    def test_velocity_follows_the_correction(self):
        body = named(self.g, capsule(self.g, 10, 60), "/rig/body")
        cloth = vex(self.g, tube(self.g, 10.6, -12, 12), """
            @P -= normalize(set(@P.x, 0, @P.z)) * .2 * (@Frame - 1) * smooth(0, 4, 4 - abs(@P.y));
            v@v = 0;""")
        fixed = self.node("repair_cloth_on_body", cloth, body, update_v=1)
        hou.setFrame(7)
        raw7, fix7 = positions(cloth), positions(fixed)
        velocity = fixed.geometry().pointFloatAttribValues("v")
        hou.setFrame(6)
        raw6, fix6 = positions(cloth), positions(fixed)
        want = [((a - b) - (c - d)) * hou.fps() for a, b, c, d in zip(fix7, raw7, fix6, raw6)]
        self.assertGreater(max(map(abs, want)), 1.0)
        self.assertLess(max(abs(a - b) for a, b in zip(velocity, want)), 0.02)


class Layers(Case):
    def scene(self, rim=6.0):
        body = capsule(self.g, 10, 60)
        return body, tube(self.g, 11, -20, rim)

    def tucked_shirt(self, painted_to, rim=6.0):
        return vex(self.g, tube(self.g, 11.2, -10, 20, 120, 150), """
            vector out = normalize(set(@P.x, 0, @P.z));
            f@tucked = @P.y < %f;
            @P += out * (@P.y < %f ? .25 * sin(atan2(@P.z, @P.x) * 5) - .1 : .5 * smooth(%f, %f, @P.y));"""
                   % (painted_to, rim, rim, rim + 1.5))

    def test_lifts_the_outer_layer_only(self):
        body, pants = self.scene()
        shirt = vex(self.g, tube(self.g, 11.4, -6, 20, 80, 150), """
            @P -= normalize(set(@P.x, 0, @P.z)) * .9 * smooth(.2, 1, sin(atan2(@P.z, @P.x) * 4 + @P.y * .3));""")
        fixed = self.node("repair_cloth_layers", body, pants, shirt)
        self.assertGreater(crossings(pants, shirt), 500)
        self.assertEqual(crossings(self.out(fixed, 0), self.out(fixed, 1)), 0)
        self.assertEqual(max(moves(positions(pants), positions(fixed, 0))), 0.0)
        self.assertQuiet(fixed)

    def test_tucked_in(self):
        body, pants = self.scene()
        shirt = self.tucked_shirt(6.0)
        fixed = self.node("repair_cloth_layers", body, pants, shirt)
        self.assertGreater(crossings(pants, shirt), 500)
        self.assertEqual(crossings(self.out(fixed, 0), self.out(fixed, 1)), 0)
        self.assertEqual(inside(self.out(fixed, 1), body), 0)

    def test_tuck_painted_short_is_carried_to_the_edge(self):
        body, pants = self.scene()
        shirt = self.tucked_shirt(4.5)
        exact = self.node("repair_cloth_layers", body, pants, shirt, tuck_snap=0)
        snapped = self.node("repair_cloth_layers", body, pants, shirt)
        self.assertGreater(crossings(self.out(exact, 0), self.out(exact, 1)), 50)
        self.assertEqual(crossings(self.out(snapped, 0), self.out(snapped, 1)), 0)

    def test_hem_moves_as_one(self):
        """Lifting a hem's inner wall alone sends it through the outer one."""
        body, pants = self.scene()
        # A shirt turned under at the hem: down the outside, back up the inside.
        shirt = vex(self.g, tube(self.g, 11, 0, 20, 100, 150), """
            float down = 20 - @P.y, hem = 17;            // how far along the cloth
            vector out = normalize(set(@P.x, 0, @P.z));
            float r = down < hem ? 11.5 : 11.2, wave = -.5 * smooth(.2, 1, sin(atan2(@P.z, @P.x) * 5));
            @P = out * (r + wave) + set(0, down < hem ? 18 - down : 1 + (down - hem), 0);""")
        fixed = self.node("repair_cloth_layers", body, pants, shirt)
        self.assertEqual(self_crossings(shirt), 0)
        self.assertGreater(crossings(pants, shirt), 100)
        out = self.out(fixed, 1)
        self.assertEqual(crossings(pants, out), 0)
        self.assertEqual(self_crossings(out), 0)

    def test_three_layers(self):
        body, pants = self.scene()
        wavy = "@P += normalize(set(@P.x, 0, @P.z)) * .4 * sin(atan2(@P.z, @P.x) * %d + @P.y * .4);"
        shirt = vex(self.g, tube(self.g, 11.2, -8, 18, 80, 150), wavy % 4)
        coat = vex(self.g, tube(self.g, 11.5, -10, 20, 80, 150), wavy % 7)
        # The outer layer can only settle once the middle one has.
        fixed = self.node("repair_cloth_layers", body, pants, shirt, coat, passes=8)
        outs = [self.out(fixed, i) for i in range(3)]
        for a, b, c, d in ((pants, shirt, outs[0], outs[1]), (shirt, coat, outs[1], outs[2])):
            self.assertGreater(crossings(a, b), 100)
            self.assertEqual(crossings(c, d), 0)
        self.assertEqual(crossings(outs[0], outs[2]), 0)

    def test_output_is_clean(self):
        body, pants = self.scene()
        fixed = self.node("repair_cloth_layers", body, pants, self.tucked_shirt(6.0), keep_diagnostics=0)
        self.assertEqual(attribs(fixed, 1), {"point": ["P", "tucked"], "vertex": [], "prim": [], "detail": []})


class Folds(Case):
    N = 161

    def sheet(self, squeeze, at=(0, 0, 0)):
        grid = sop(self.g, "grid", size=(40, 40), rows=self.N, cols=self.N)
        return place(self.g, vex(self.g, grid, "if (@Frame > 1) { %s }" % squeeze), t=at)

    def heights(self, node):
        node.geometry()
        return node.geometry().pointFloatAttribValues("folds_height")

    def test_no_folds_without_compression(self):
        cloth = self.sheet("@P = set(@P.x, sin(@P.z * .2) * 3, @P.z) + {5, 2, 1};")   # bent and stretched
        node = self.node("add_cloth_folds", cloth)
        hou.setFrame(2)
        self.assertEqual(max(moves(positions(cloth), positions(node))), 0.0)
        self.assertQuiet(node)

    def test_rolling_cloth_is_not_compression(self):
        cloth = self.sheet("float a = @P.x / 8; @P = set(sin(a) * 8, 8 - cos(a) * 8, @P.z);")
        node = self.node("add_cloth_folds", cloth)
        hou.setFrame(2)
        self.assertEqual(max(moves(positions(cloth), positions(node))), 0.0)

    def test_folds_give_back_the_lost_length(self):
        for lost in (0.04, 0.08, 0.15):
            cloth = self.sheet("@P.x *= %f;" % (1 - lost))
            node = self.node("add_cloth_folds", cloth, onset=0, onset_softness=0.1, fine_detail=0, irregularity=0)
            hou.setFrame(2)
            p, n = positions(node), self.N
            total = 0.0
            for row in range(n):
                for i in range(n - 1):
                    a, b = (row * n + i) * 3, (row * n + i + 1) * 3
                    total += math.dist(p[a:a + 3], p[b:b + 3])
            recovered = (total / n - 40 * (1 - lost)) / (40 * lost)
            print("\n    %d%% lost: %.0f%% of it given back" % (lost * 100, recovered * 100), end="")
            self.assertGreater(recovered, 0.7)
            self.assertLess(recovered, 1.4)

    def across_and_along(self, node, dx, dz):
        """How fast the height changes across the folds, against along them."""
        h, n = self.heights(node), self.N
        def rough(x, z):
            return sum((h[(r + z) * n + c + x] - h[r * n + c]) ** 2
                       for r in range(20, n - 20) for c in range(20, n - 20))
        return rough(dx, dz) / max(rough(*((dz, -dx))), 1e-12)

    def test_folds_run_across_the_squeeze(self):
        node = self.node("add_cloth_folds", self.sheet("@P.x *= .9;"), keep_attributes=1)
        hou.setFrame(2)
        self.assertGreater(self.across_and_along(node, 2, 0), 8)

    def test_shear_folds_on_the_diagonal(self):
        shear = "float a = .15; vector p = @P; @P = set(p.x * cos(a) + p.z * sin(a), 0, p.z * cos(a) + p.x * sin(a));"
        node = self.node("add_cloth_folds", self.sheet(shear), keep_attributes=1)
        hou.setFrame(2)
        ratio = self.across_and_along(node, 2, 2)
        self.assertGreater(max(ratio, 1 / ratio), 8)
        self.assertGreater(max(map(abs, self.heights(node))), 0.2)

    def test_folds_do_not_depend_on_distance_from_the_origin(self):
        turn = """float a = radians(30 * (@P.z + 20) / 40); vector d = set(cos(a), 0, sin(a));
                  @P -= d * dot(@P, d) * .1;"""
        counts = []
        for at in ((0, 0, 0), (150, 0, 150)):
            node = self.node("add_cloth_folds", self.sheet(turn, at), keep_attributes=1, fine_detail=0)
            hou.setFrame(2)
            h, n = self.heights(node), self.N
            lines = [h[r * n:(r + 1) * n] for r in range(0, n, 10)], [h[c::n] for c in range(0, n, 10)]
            counts.append([sum(a * b < 0 for line in some for a, b in zip(line, line[1:])) for some in lines])
            hou.setFrame(1)
        for near, far in zip(*counts):
            self.assertLess(abs(near - far), 0.35 * max(near, far), counts)

    def test_pattern_rides_with_the_cloth(self):
        still = self.sheet("@P.x *= .9;")
        moved = self.sheet("@P.x *= .9; @P = qrotate(quaternion(1.1, normalize({1, 2, 3})), @P) + {30, 80, -20};")
        a = self.node("add_cloth_folds", still, keep_attributes=1)
        b = self.node("add_cloth_folds", moved, keep_attributes=1)
        hou.setFrame(2)
        self.assertLess(max(abs(x - y) for x, y in zip(self.heights(a), self.heights(b))), 0.02)

    def test_smooth_in_time(self):
        """A steady squeeze may not make any point jump."""
        cloth = self.sheet("@P.x *= 1 - .1 * clamp((@Frame - 1) / 24, 0, 1);")
        node = self.node("add_cloth_folds", cloth, keep_attributes=1)
        frames = []
        for frame in range(1, 26, 2):
            hou.setFrame(frame)
            frames.append(self.heights(node))
        top = max(map(abs, frames[-1]))
        jump = max(abs(x - y) for a, b in zip(frames, frames[1:]) for x, y in zip(a, b))
        self.assertGreater(top, 0.3)
        self.assertLess(jump, 0.25 * top)

    def test_metres_and_centimetres_agree(self):
        cloth = self.sheet("@P.x *= .9;")
        cm = self.node("add_cloth_folds", cloth)
        m = self.node("add_cloth_folds", place(self.g, cloth, s=0.01))
        hou.setFrame(2)
        self.assertLess(max(moves(positions(cm), [v * 100 for v in positions(m)])), 0.05)

    def test_mismatched_reference_warns_and_does_nothing(self):
        cloth = self.sheet("@P.x *= .9;")
        node = self.node("add_cloth_folds", cloth, sop(self.g, "grid", rows=5, cols=5), reference_source="input")
        hou.setFrame(2)
        self.assertEqual(max(moves(positions(cloth), positions(node))), 0.0)
        self.assertTrue(any("cannot be compared" in w for w in node.warnings()))

    def test_hem_is_held_flat(self):
        """Two walls facing opposite ways may not be pushed through each other."""
        sheet = self.sheet("@P.x *= .9;")
        wall = vex(self.g, sop(self.g, "reverse", sheet), "if (@P.z < 14) removeprim(0, @primnum, 1);", "prim")
        cloth = sop(self.g, "merge", sheet, place(self.g, wall, t=(0, -0.3, 0)))
        node = self.node("add_cloth_folds", cloth, keep_attributes=1)
        hou.setFrame(2)
        h, z = self.heights(node), positions(cloth)[2::3]
        self.assertEqual(max(abs(a) for a, b in zip(h, z) if b > 14.5), 0.0)
        self.assertGreater(max(abs(a) for a, b in zip(h, z) if b < 8), 0.2)

    def test_folds_never_cross_the_cloth(self):
        """A narrow tube, squeezed lengthways and folded deeper than it is wide."""
        tight = vex(self.g, sop(self.g, "reverse", tube(self.g, 0.8, -10, 10, 160, 24)),
                    "if (@Frame > 1) @P.y *= .85;")
        node = self.node("add_cloth_folds", tight, height=2)
        hou.setFrame(2)
        raw = sop(self.g, "object_merge", objpath1=node.node("apply_folds").path())
        self.assertGreater(self_crossings(raw), 50)
        self.assertEqual(self_crossings(node), 0)
        self.assertGreater(max(moves(positions(tight), positions(node))), 0.2)

    def test_warns_when_the_mesh_is_too_coarse(self):
        node = self.node("add_cloth_folds", self.sheet("@P.x *= .9;"), fold_width=0.6)
        node.geometry()
        self.assertTrue(any("four edges" in w for w in node.warnings()))

    def test_output_is_clean(self):
        node = self.node("add_cloth_folds", self.sheet("@P.x *= .9;"), keep_diagnostics=0)
        hou.setFrame(2)
        self.assertEqual(attribs(node), {"point": ["P"], "vertex": [], "prim": [], "detail": []})


class Package(Case):
    def test_every_node_is_finished(self):
        """Help, icon, labels, menu and a tooltip on every control."""
        for module in build.MODULES:
            kind = hou.nodeType(hou.sopNodeTypeCategory(), NODES[module.NAME])
            sections = kind.definition().sections()
            self.assertTrue({"Help", "IconSVG", "MessageNodes", "Tools.shelf"} <= set(sections))
            self.assertIn("Cloth Repair", sections["Tools.shelf"].contents())
            self.assertGreater(len(sections["Help"].contents()), 800)
            self.assertGreater(len(sections["IconSVG"].contents()), 200)
            node = self.node(module.NAME)
            self.assertEqual(node.inputLabels()[:len(module.INPUTS)], tuple(module.INPUTS))
            for parm in node.parms():
                template = parm.parmTemplate()
                if template.type() in (hou.parmTemplateType.FolderSet, hou.parmTemplateType.Label):
                    continue
                self.assertTrue(template.help(), "%s.%s" % (module.NAME, parm.name()))


if __name__ == "__main__":
    unittest.main(verbosity=2)
