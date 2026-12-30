# SPDX-License-Identifier: AGPL-3.0-only
import math
import unittest

from fixtures import X0, Y0, cap, footprint, keepout, make_board, pad, segment, via
from pcbkit import board, place, routed, silk


def chip(x, y, ref="U1", **kw):
    """3 x 3 mm, pin 1 (VCC) and 2 (GND) on the left side, pin 3 on the right."""
    return footprint(ref, x, y, [pad("1", -1.5, -0.5, "VCC"), pad("2", -1.5, 0.5, "GND"), pad("3", 1.5, 0, "SIG")], yard=(2, 1.5), **kw)


class Place(unittest.TestCase):
    def test_near_puts_a_capacitor_beside_its_pin(self):
        b = make_board(self, chip(20, 15), cap("C1", 35, 5, "VCC"))
        spots = place.near(b, "C1", "U1.1")
        self.assertTrue(spots)
        self.assertEqual(spots, sorted(spots))
        _, x, y, rot = spots[0]
        c = b.part("C1")
        self.assertEqual((c.x, c.y, c.rot), (X0 + 35, Y0 + 5, 0))       # only looked, nothing moved
        c.move(X0 + x, Y0 + y, rot)
        self.assertGreaterEqual(board.convex_gap(c.courtyard(), b.part("U1").courtyard()), 0.25 - 1e-6)
        hot, pin = c.pad("1"), b.part("U1").pad("1")
        # courtyard of the chip reaches 0.5 mm past the pad centre; 0.25 gap and 0.5 to the capacitor pad follow
        self.assertLess(math.dist(hot.at, pin.at), 2.0)
        self.assertLess(math.dist(hot.at, pin.at), math.dist(c.pad("2").at, pin.at))

    def test_near_needs_a_placed_host(self):
        b = make_board(self, chip(60, 15), cap("C1", 35, 5, "VCC"))
        with self.assertRaisesRegex(ValueError, "place U1 before"):
            place.near(b, "C1", "U1.1")

    def rules(self, *items, cfg=None):
        out, _, _ = place.check(make_board(self, *items), cfg)
        found = {}
        for _, rule, text in out:
            found.setdefault(rule, []).append(text)
        return found

    def test_small_capacitor_farther_than_a_large_one(self):
        wrong = self.rules(chip(20, 15), cap("C1", 17, 14.5, "VCC", "10u", props={"Decouples": "U1.1"}),
                           cap("C2", 14, 14.5, "VCC", "100n", props={"Decouples": "U1.1"}))
        self.assertIn("HR-1 order", wrong)
        self.assertIn("C1", wrong["HR-1 order"][0])
        self.assertIn("HR-1 distance", wrong)               # 100n sits 4 mm away, at most 2
        right = self.rules(chip(20, 15), cap("C1", 14, 14.5, "VCC", "10u", props={"Decouples": "U1.1"}),
                           cap("C2", 17, 14.5, "VCC", "100n", props={"Decouples": "U1.1"}))
        self.assertNotIn("HR-1 order", right)

    def test_supply_pin_without_a_capacitor(self):
        def u(kind="power_in"):
            typed = pad("1", 0, 0, "VCC")[:-1] + ' (pinfunction "VDDA") (pintype "%s"))' % kind
            return footprint("U1", 10, 15, [typed, pad("2", 0, 2, "GND"), pad("3", 2, 2, "S")])
        text = "U1.1 (VDDA): the nearest capacitor on VCC is %s mm away"
        far = self.rules(u(), cap("C1", 20, 15, "VCC"))
        self.assertEqual(far["HR-1 no capacitor"], [text % "8.9"])      # 9.5 centre to centre, 0.3 mm per pad
        self.assertEqual(self.rules(u())["HR-1 no capacitor"], ["U1.1 (VDDA): VCC has no capacitor"])
        self.assertEqual(self.rules(u(), cap("C1", 20, 15, "VCC", gnd="S"))["HR-1 no capacitor"], ["U1.1 (VDDA): VCC has no capacitor"])
        self.assertNotIn("HR-1 no capacitor", self.rules(u(), cap("C1", 13, 15, "VCC")))
        self.assertNotIn("HR-1 no capacitor", self.rules(u("input")))

    def test_one_microfarad_may_stand_behind_a_small_one(self):
        far = cap("C1", 14, 14.5, "VCC", "1u", props={"Decouples": "U1.1"})
        near = cap("C2", 17, 14.5, "VCC", "100n", props={"Decouples": "U1.1"})
        self.assertNotIn("HR-1 distance", self.rules(chip(20, 15), far, near))
        self.assertIn("HR-1 distance", self.rules(chip(20, 15), far))

    def test_loop_of_a_buck_converter(self):
        def parts(x):
            vin = pad("1", -1, 0, "VIN")[:-1] + ' (pintype "power_in"))'
            return (footprint("U1", 10, 10, [vin, pad("2", 0, 1, "GND"), pad("3", 1, 0, "SW")]),
                    footprint("L1", 20, 10, [pad("1", 0, 0, "SW"), pad("2", 3, 0, "VOUT")]),
                    footprint("C9", 23, 14, [pad("1", 0, 0, "VOUT"), pad("2", 0, 2, "GND")]),          # not in the loop
                    footprint("C1", 9, 12, [pad("1", 0, 0, "VIN"), pad("2", 1, 0, "GND")]),
                    footprint("D1", x, 12, [pad("1", 0, 0, "SW"), pad("2", 1, 0, "GND")]))
        self.assertNotIn("HR-4 switching loop", self.rules(*parts(11)))
        far = self.rules(*parts(20))["HR-4 switching loop"]
        self.assertEqual(len(far), 1)
        self.assertIn("U1: input capacitor C1, ground, diode D1", far[0])

    def test_an_antenna_module_may_overhang(self):
        self.assertIn("part-at-edge", self.rules(chip(1, 15)))
        self.assertNotIn("part-at-edge", self.rules(chip(1, 15, lib="RF_Module:X")))

    def test_a_connector_to_another_board_may_stand_inside(self):
        two = [pad("1", -1, 0, "A"), pad("2", 1, 0, "B")]
        found = self.rules(footprint("J1", 20, 10, two, lib="Connector_JST:JST_PH_S2B"),
                           footprint("J2", 20, 15, two, lib="Connector_PinSocket_2.54mm:PinSocket_1x02"),
                           footprint("J3", 20, 20, two, lib="My:Hirose_DF40C-60DS"))
        self.assertEqual([t.split()[0] for t in found["connector-inside"]], ["J1"])

    def test_turning_a_part_that_stands_at_a_negative_angle(self):
        pads = [pad(str(i), 3 * (i - 3.5), 0, "N%d" % i) for i in range(1, 7)]
        far = [footprint("R%d" % i, 5 + 5 * i, 5, [pad("1", 0, 0, "N%d" % i)]) for i in range(1, 7)]
        found = [place.turns(make_board(self, footprint("U1", 20, 18, pads, rot=r), *far)) for r in (-90, 270)]
        self.assertEqual(found[0], found[1])
        self.assertEqual(found[0][0][:2], ("U1", 0))

    def test_overlap_and_outside(self):
        found = self.rules(cap("C1", 10, 10, "VCC"), cap("C2", 11, 10, "VCC"), cap("C3", 45, 10, "VCC"), cap("C4", 1.1, 20, "VCC"))
        self.assertEqual(found["courtyard-overlap"], ["C1 and C2 by 1.00 mm"])
        self.assertEqual(found["not-placed"], ["C3"])
        self.assertEqual(len(found["part-at-edge"]), 1)     # C4's courtyard is 0.1 mm from the edge
        self.assertTrue(found["part-at-edge"][0].startswith("C4: 0.10 mm"))

    def test_ratsnest_is_the_shortest_tree(self):
        b = make_board(self, *(footprint("R%d" % i, x, y, [pad("1", 0, 0, "A")]) for i, (x, y) in enumerate(((5, 5), (20, 5), (10, 5)), 1)))
        edges = place.ratsnest(b)["A"]
        self.assertEqual(sorted(round(d, 6) for _, _, d in edges), [5, 10])


class Clashes(unittest.TestCase):
    def found(self, *items, clearance=0.2):
        return [t for _, _, t in routed.clashes(make_board(self, *items), clearance)]

    R = staticmethod(lambda: footprint("R1", 10, 10, [pad("1", 0, 0, "A", w=1, h=1)]))

    def test_legal_copper(self):
        self.assertEqual(self.found(self.R(), segment((5, 10), (10, 10), "A"), segment((5, 10.8), (15, 10.8), "B"),
                                    segment((5, 12), (15, 12), "C"), segment((5, 12), (15, 12), "D", layer="B.Cu"),
                                    via((20, 10), "B"), via((21, 10), "C")), [])

    def test_short(self):
        got = self.found(segment((5, 5), (15, 5), "A"), segment((10, 2), (10, 8), "B"))
        self.assertEqual(len(got), 1)
        self.assertIn("0.00 mm from a trace of A, needs 0.20", got[0])

    def test_clearance_between_tracks_and_to_a_pad(self):
        got = self.found(segment((5, 5), (15, 5), "A"), segment((5, 5.35), (15, 5.35), "B"))     # 0.15 mm apart
        self.assertIn("0.15 mm from a trace of A", got[0])
        got = self.found(self.R(), segment((5, 10.7), (15, 10.7), "B"))                          # 0.1 mm to the pad
        self.assertEqual(len(got), 1)
        self.assertIn("0.10 mm from R1.1 (A), needs 0.20", got[0])

    def test_via_counts_on_both_layers(self):
        got = self.found(via((10, 5), "A"), segment((5, 5.3), (15, 5.3), "B", layer="B.Cu"))
        self.assertEqual(len(got), 1)

    def test_keep_out(self):
        area = keepout(8, 8, 12, 12)
        got = self.found(area, segment((5, 10), (15, 10), "A"))
        self.assertEqual(len(got), 1)
        self.assertIn("keep-out", got[0])
        self.assertEqual(self.found(area, segment((5, 10), (15, 10), "A", layer="B.Cu"), segment((5, 14), (15, 14), "B")), [])
        self.assertIn("keep-out", self.found(area, via((10, 10), "A"))[0])
        self.assertEqual(self.found(keepout(8, 8, 12, 12, tracks="allowed"), segment((5, 10), (15, 10), "A")), [])


class SupplyPaths(unittest.TestCase):
    """J1 supplies U1.1; C1 is the capacitor of that pin."""

    def found(self, *tracks, cap_x=15):
        b = make_board(self, footprint("J1", 5, 10, [pad("1", 0, 0, "VCC")]),
                       footprint("U1", 25, 10, [pad("1", 0, 0, "VCC"), pad("2", 2, 0, "GND"), pad("3", 2, 2, "S")]),
                       footprint("C1", cap_x, 10, [pad("1", 0, 0, "VCC"), pad("2", 0, 2, "GND")], value="100n",
                                 props={"Decouples": "U1.1"}),
                       *(segment(a, z, "VCC") for a, z in tracks))
        return [(rule, text) for _, rule, text in routed.supply_paths(b)]

    def test_through_the_capacitor_first(self):
        self.assertEqual(self.found(((5, 10), (15, 10)), ((15, 10), (25, 10))), [])

    def test_the_pin_is_fed_before_its_capacitor(self):
        got = self.found(((5, 10), (25, 10)), ((25, 10), (33, 10)), ((33, 10), (33, 8)), cap_x=33)
        self.assertEqual([r for r, _ in got], ["HR-1 path"])
        self.assertIn("U1.1: a trace from J1.1, 20.0 mm away", got[0][1])

    def test_an_output_is_a_source(self):
        out = pad("1", 0, 0, "VCC")[:-1] + ' (pintype "power_out"))'
        b = make_board(self, footprint("J1", 5, 10, [pad("1", 0, 0, "VCC")]), footprint("U1", 25, 10, [out, pad("2", 2, 0, "GND"), pad("3", 2, 2, "S")]),
                       footprint("C1", 33, 10, [pad("1", 0, 0, "VCC"), pad("2", 0, 2, "GND")], value="100n", props={"Decouples": "U1.1"}),
                       segment((5, 10), (33, 10), "VCC"))
        self.assertEqual(routed.supply_paths(b), [])

    def test_large_before_small_along_the_trace(self):
        b = make_board(self, footprint("U1", 25, 10, [pad("1", 0, 0, "VCC"), pad("2", 2, 0, "GND"), pad("3", 2, 2, "S")]),
                       footprint("C1", 20, 10, [pad("1", 0, 0, "VCC"), pad("2", 0, 2, "GND")], value="10u", props={"Decouples": "U1.1"}),
                       footprint("C2", 15, 10, [pad("1", 0, 0, "VCC"), pad("2", 0, 2, "GND")], value="100n", props={"Decouples": "U1.1"}),
                       segment((15, 10), (20, 10), "VCC"), segment((20, 10), (25, 10), "VCC"))
        got = [t for _, r, t in routed.supply_paths(b) if r == "HR-1 order"]
        self.assertEqual(got, ["U1.1: the trace meets C1 (10u) before C2 (100n)"])

    def test_table_of_nets(self):
        arc = '(arc (start 110 70) (mid 117.071068 72.928932) (end 120 80) (width 0.3) (layer "B.Cu") (net "A"))'     # a quarter, r = 10
        b = make_board(self, segment((0, 0), (10, 0), "A"), segment((0, 0), (0, 5), "B", width=0.5), arc, via((3, 3), "A"))
        self.assertEqual([" ".join(r.split()) for r in routed.net_table(b)],
                         ["A 25.7 mm F.Cu 10.0 B.Cu 15.7 width 0.2/0.3 1 via(s)", "B 5.0 mm F.Cu 5.0 width 0.5 0 via(s)"])
        self.assertEqual(len(routed.net_table(b, ["B*"])), 1)

    def test_corners(self):
        b = make_board(self, segment((5, 5), (10, 5), "A"), segment((10, 5), (10, 10), "A"),
                       segment((20, 5), (25, 5), "A"), segment((25, 5), (28, 8), "A"))
        self.assertEqual([(round(p[0] - X0, 3), round(p[1] - Y0, 3)) for p, _ in routed.corners(b)], [(10, 5)])


class Silk(unittest.TestCase):
    def reference(self, b, ref):
        """World box of the reference text of `ref`, from the written property (hand formula for its size)."""
        f = b.part(ref)
        prop = next(n for n in f.node if isinstance(n, list) and n[:1] == ["property"] and n[1] == "Reference")
        at = next(c for c in prop if isinstance(c, list) and c[0] == "at")
        dx, dy = board.rotate(float(at[1]), float(at[2]), f.rot)
        size = float(next(c for c in prop if isinstance(c, list) and c[0] == "effects")[1][1][1])
        w, h = len(ref) * size * 0.93, size * 1.1
        if float(at[3]) % 180 == 90:
            w, h = h, w
        hidden = any(isinstance(c, list) and c[0] == "hide" for c in prop)
        return hidden, (f.x + dx - w / 2, f.y + dy - h / 2, f.x + dx + w / 2, f.y + dy + h / 2)

    def test_reference_is_moved_off_the_pads(self):
        # the text starts on top of the pads
        b = make_board(self, footprint("R1", 20, 15, [pad("1", -0.5, 0), pad("2", 0.5, 0)], yard=(1, 0.6)),
                       footprint("R2", 20, 13.6, [pad("1", -0.5, 0), pad("2", 0.5, 0)], yard=(1, 0.6)))
        moved, hidden = silk.tidy(b)
        self.assertEqual((moved, hidden), (2, []))
        pads = [(p.at[0] - p.box[0], p.at[1] - p.box[1], p.at[0] + p.box[0], p.at[1] + p.box[1]) for f in b.fps for p in f.pads]
        boxes = [self.reference(b, r)[1] for r in ("R1", "R2")]
        overlap = lambda a, c: a[0] < c[2] and c[0] < a[2] and a[1] < c[3] and c[1] < a[3]  # noqa: E731
        for box in boxes:
            self.assertFalse(any(overlap(box, p) for p in pads))
        self.assertFalse(overlap(*boxes))

    def test_hidden_when_there_is_no_room(self):
        b = make_board(self, footprint("R1", 1.2, 0.8, [pad("1", -0.5, 0), pad("2", 0.5, 0)], yard=(1, 0.6)), size=(2.4, 1.6))
        self.assertEqual(silk.tidy(b), (0, ["R1"]))
        self.assertTrue(self.reference(b, "R1")[0])


if __name__ == "__main__":
    unittest.main()
