# SPDX-License-Identifier: AGPL-3.0-only
import contextlib
import io
import unittest

import fixtures
from pcbkit import blocks, sch, schcheck
from pcbkit.sexpr import find, find_all, props, value

G = 1.27
PARTS = """
[r10k]
symbol = "Device:R"
value = "10k"
footprint = "Resistor_SMD:R_0603_1608Metric"
mpn = "RC0603-10K"
lcsc = "C25804"

[100n]
value = "100n"
footprint = "Capacitor_SMD:C_0603_1608Metric"
mpn = "CL10B104"
"""


class Base(unittest.TestCase):
    def project(self, parts=False, **kw):
        root = fixtures.symbol_project(fixtures.tmpdir(self))
        if parts:
            (root / "parts.toml").write_text(PARTS)
            kw["parts"] = root / "parts.toml"
        return sch.Project(root / "t", **kw)

    def nets(self, prj):
        return fixtures.nets(prj.save())

    def assertNet(self, prj, *members):
        got = self.nets(prj)
        self.assertIn(frozenset(members), got, "nets are %s" % sorted(map(sorted, got)))

    def marks(self, sheet, kind):
        """Points (grid steps) of the items of one kind that the sheet writes."""
        out = []
        for n in sheet.nodes():
            if n[0] == kind:
                at = find(n, "at")
                out.append((round(at[1] / G, 3), round(at[2] / G, 3)))
        return sorted(out)


class Parts(Base):
    def test_pin_lands_on_the_point(self):
        s = self.project().root
        r = s.part("R1", "Device:R", (20, 30), "1k", pin="1")
        self.assertEqual(r["1"], (20, 30))
        self.assertEqual(r["2"], (20, 36))              # 7.62 mm = 6 steps below
        self.assertEqual(r["1"].out(2), (20, 28))

    def test_pin_names_and_errors(self):
        s = self.project().root
        u = s.part("U1", "t:CHIP", (50, 50))
        self.assertEqual(u["PA0"], u[1])
        with self.assertRaisesRegex(sch.DrawError, "no pin"):
            u["PB9"]
        with self.assertRaisesRegex(sch.DrawError, "several pins"):
            u["IO"]
        self.assertEqual(len(u.all("IO")), 2)
        with self.assertRaisesRegex(sch.DrawError, "used twice"):
            s.part("U1", "Device:R", (10, 10))

    def test_wires_join_pins(self):
        prj = self.project()
        s = prj.root
        a = s.part("R1", "Device:R", (20, 30), "1k", pin="1")
        b = s.part("R2", "Device:R", (40, 40), "1k", pin="1")
        s.wire(a["1"], b["1"])
        self.assertEqual(self.nets(prj), {frozenset({"R1.1", "R2.1"})})

    def test_junction_only_where_three_ends_meet(self):
        s = self.project().root
        s.wire((10, 10), (20, 10), (20, 20))            # a corner: none
        s.wire((30, 10), (40, 10))
        s.wire((35, 10), (35, 15))                      # a T: one
        s.wire((50, 10), (60, 10))
        s.wire((55, 5), (55, 15))                       # a crossing: none
        self.assertEqual(self.marks(s, "junction"), [(35, 10)])

    def test_junction_at_a_pin_with_two_wires(self):
        s = self.project().root
        r = s.part("R1", "Device:R", (20, 30), pin="1")
        s.wire(r["1"], (15, 30))
        self.assertEqual(self.marks(s, "junction"), [])
        s.wire(r["1"], (25, 30))
        self.assertEqual(self.marks(s, "junction"), [(20, 30)])

    def test_labels_connect_by_name(self):
        prj = self.project()
        s = prj.root
        u = s.part("U1", "t:CHIP", (50, 50))
        r = s.part("R1", "Device:R", (20, 30), pin="1")
        s.labels(u, {"PA0": "SDA", "PA1": "SCL"}, stub=4)
        s.label("SDA", r["1"])
        self.assertNet(prj, "R1.1", "U1.1", "SDA")
        self.assertIn((u["PA0"].x - 4, u["PA0"].y), self.marks(s, "label"))

    def test_supply_symbols_connect_by_name(self):
        prj = self.project()
        s = prj.root
        a = s.part("R1", "Device:R", (20, 30), pin="1")
        b = s.part("R2", "Device:R", (40, 30), pin="1")
        s.gnd(a["2"])
        s.gnd(b["2"])
        s.power("+5V", a["1"])                          # no such symbol: drawn as an arrow with this name
        s.power("+5V", b["1"])
        self.assertEqual(self.nets(prj), {frozenset({"R1.2", "R2.2", "GND"}), frozenset({"R1.1", "R2.1", "+5V"})})

    def test_supply_on_a_pin_that_points_the_wrong_way_turns(self):
        prj = self.project()
        s = prj.root
        r = s.part("R1", "Device:R", (20, 30), pin="1", rot=90)          # horizontal
        s.gnd(r["1"])
        self.assertNet(prj, "R1.1", "GND")
        sc = schcheck.load(prj.save())
        self.assertNotIn("power-direction", [f[1] for f in schcheck.lint(sc)])
        ground = next(p for p in sc.parts if p.power)
        self.assertGreater(ground.pins[0].y, r["1"].y)

    def test_rail_on_horizontal_pins(self):
        for net in ("GND", "+3V3"):
            with self.subTest(net=net):
                prj = self.project()
                u = prj.root.part("U1", "t:CHIP", (50, 50))
                prj.root.rail(net, [u["PA1"], u["PA0"]])
                self.assertNet(prj, "U1.1", "U1.2", net)
                supply = next(p for p in schcheck.load(prj.save()).parts if p.power)
                if net == "GND":
                    self.assertGreater(supply.pins[0].y, u["PA1"].y)     # below the lowest pin
                else:
                    self.assertLess(supply.pins[0].y, u["PA0"].y)        # above the highest

    def test_rail_on_vertical_pins(self):
        prj = self.project()
        s = prj.root
        a = s.part("R1", "Device:R", (20, 30), pin="1")
        b = s.part("R2", "Device:R", (30, 30), pin="1")
        s.rail("GND", [b["2"], a["2"]], stub=2)
        self.assertNet(prj, "R1.2", "R2.2", "GND")

    def test_rail_refuses_mixed_directions(self):
        s = self.project().root
        u = s.part("U1", "t:CHIP", (50, 50))
        with self.assertRaisesRegex(sch.DrawError, "different directions"):
            s.rail("GND", [u["PA0"], u["VDD"]])

    def test_nc_rest_marks_only_untouched_pins(self):
        s = self.project().root
        u = s.part("U1", "t:CHIP", (50, 50))
        s.label("A", u["PA0"])
        s.power("+3V3", u["VDD"])
        s.gnd(u["GND"])
        r = s.part("R1", "Device:R", u[3], pin="1")               # a part straight on pin 3
        with contextlib.redirect_stdout(io.StringIO()) as out:
            s.nc_rest(u)
        self.assertEqual(self.marks(s, "no_connect"), sorted([tuple(u["PA1"]), tuple(u[4])]))
        self.assertIn("U1 left open: 2=PA1 4=IO", out.getvalue())
        self.assertIsNotNone(r)

    def test_nc_rest_leaves_a_pin_in_the_middle_of_a_wire(self):
        s = self.project().root
        u = s.part("U1", "t:CHIP", (50, 50))
        s.wire(u["PA0"].up(4), u["PA0"].down(2))        # pin 1 lies inside this wire, and is split there
        with contextlib.redirect_stdout(io.StringIO()):
            s.nc_rest(u)
        self.assertNotIn(tuple(u["PA0"]), self.marks(s, "no_connect"))

    def test_nc_rest_leaves_a_pin_with_a_label_on_it(self):
        s = self.project().root
        u = s.part("U1", "t:CHIP", (50, 50))
        s.label("A", u["PA0"], stub=0)
        with contextlib.redirect_stdout(io.StringIO()):
            s.nc_rest(u)
        self.assertNotIn(tuple(u["PA0"]), self.marks(s, "no_connect"))


class Stock(Base):
    def written(self, prj, ref):
        from pcbkit import sexpr
        root = sexpr.parse(prj.save().read_text())
        node = next(n for n in find_all(root, "symbol") if props(n)["Reference"] == ref)
        return str(value(node, "lib_id")), props(node)

    def test_key_as_lib_id(self):
        prj = self.project(parts=True)
        prj.root.part("R1", "r10k", (20, 30))
        lib, p = self.written(prj, "R1")
        self.assertEqual(lib, "Device:R")
        self.assertEqual((p["Value"], p["Footprint"], p["MPN"], p["LCSC"]),
                         ("10k", "Resistor_SMD:R_0603_1608Metric", "RC0603-10K", "C25804"))

    def test_key_as_value(self):
        prj = self.project(parts=True)
        prj.root.part("C1", "Device:C", (20, 30), "100n", decouples="U1.24")
        lib, p = self.written(prj, "C1")
        self.assertEqual(lib, "Device:C")
        self.assertEqual((p["Value"], p["Footprint"], p["MPN"], p["Decouples"]),
                         ("100n", "Capacitor_SMD:C_0603_1608Metric", "CL10B104", "U1.24"))

    def test_blocks_leave_the_footprint_to_the_parts_file(self):
        prj = self.project(parts=True)
        blocks.caps(prj.root, (20, 20), [("C1", "100n", "0805")])
        self.assertEqual(self.written(prj, "C1")[1]["Footprint"], "Capacitor_SMD:C_0603_1608Metric")

    def test_same_script_same_bytes(self):
        def draw():
            prj = self.project(parts=True, title="T")
            s = prj.root
            blocks.caps(s, (20, 20), [("C1", "100n", "U1.1")], rail="+3V3")
            u = s.part("U1", "t:CHIP", (60, 50))
            s.labels(u, {"PA0": "SDA"})
            r = s.part("R1", "r10k", (90, 30))
            s.gnd(r["2"])
            child = s.sheet("Sub", "sub.kicad_sch", (100, 80), (20, 10), left=["SDA:in"])
            child.part("R2", "r10k", (30, 30))
            prj.save()
            return {f.name: f.read_bytes() for f in prj.dir.glob("t.kicad_*")} | {"sub": (prj.dir / "sub.kicad_sch").read_bytes()}
        self.assertEqual(draw(), draw())


class Blocks(Base):
    def test_caps(self):
        for extras in (("U1.24", "0805"), ("0805", "U1.24")):
            with self.subTest(extras=extras):
                prj = self.project()
                end = blocks.caps(prj.root, (20, 20), [("C1", "10u") + extras, ("C2", "100n", "U1.24")], rail="+3V3")
                self.assertEqual(self.nets(prj), {frozenset({"C1.1", "C2.1", "+3V3"}), frozenset({"C1.2", "C2.2", "GND"})})
                c1, c2 = [p for p in prj.root.parts if p.ref.startswith("C")]
                self.assertEqual((c1.value, c1.fields["Decouples"], c1.fields["Footprint"]),
                                 ("10u", "U1.24", "Capacitor_SMD:C_0805_2012Metric"))
                self.assertEqual(c2.fields["Footprint"], "Capacitor_SMD:C_0402_1005Metric")
                self.assertEqual(end, c2["1"].up(2))

    def test_pull_up_and_down(self):
        prj = self.project()
        s = prj.root
        r = s.part("R9", "Device:R", (30, 40), pin="1")
        blocks.pull(s, "R1", "10k", r["1"].up(2), "+3V3")
        s.wire(r["1"], r["1"].up(2))
        blocks.pull(s, "R2", "100k", r["2"], "GND")
        nets = self.nets(prj)
        self.assertIn(frozenset({"R1.1", "+3V3"}), nets)        # pin 1 up, at the supply
        self.assertIn(frozenset({"R1.2", "R9.1"}), nets)
        self.assertIn(frozenset({"R2.1", "R9.2"}), nets)
        self.assertIn(frozenset({"R2.2", "GND"}), nets)

    def test_series_in_both_directions(self):
        for direction in (1, -1):
            with self.subTest(direction=direction):
                prj = self.project()
                s = prj.root
                a = s.part("R9", "Device:R", (40, 40), pin="1")
                far = blocks.series(s, "R1", "22", a["1"], direction=direction)
                self.assertEqual(far.y, a["1"].y)
                self.assertGreater((far.x - a["1"].x) * direction, 3)
                s.label("OUT", far, side="right" if direction > 0 else "left")
                nets = self.nets(prj)
                self.assertIn(frozenset({"R1.1", "R9.1"}), nets)
                self.assertEqual(far, s.parts[-1]["2"])

    def test_divider(self):
        prj = self.project()
        tap = blocks.divider(prj.root, (30, 20), ("R1", "10k"), ("R2", "3k3"), rail="+3V3")
        prj.root.label("MID", tap, side="right")
        nets = self.nets(prj)
        self.assertEqual(nets, {frozenset({"R1.1", "+3V3"}), frozenset({"R1.2", "R2.1", "MID"}), frozenset({"R2.2", "GND"})})

    def test_led_to_ground_and_to_supply(self):
        for net in ("GND", "+3V3"):
            with self.subTest(net=net):
                prj = self.project()
                s = prj.root
                r = s.part("R9", "Device:R", (20, 40), pin="1")
                blocks.led(s, "D1", "green", "R1", "1k", r["1"], net=net)
                nets = self.nets(prj)
                near, far = ("D1.2", "D1.1") if net == "GND" else ("D1.1", "D1.2")      # 1 = K, 2 = A
                self.assertIn(frozenset({"R9.1", "R1.1"}), nets)
                self.assertIn(frozenset({"R1.2", near}), nets)
                self.assertIn(frozenset({far, net}), nets)

    def crystal(self, lib):
        prj = self.project()
        s = prj.root
        u = s.part("U1", "t:CHIP", (50, 50))
        blocks.crystal(s, "Y1", "8MHz", u[3], u[4], (("C1", "18p"), ("C2", "22p")), lib=lib)
        return prj

    def test_crystal(self):
        # pin 3 is the upper chip pin (osc in): it reaches one end of the crystal and C1, pin 4 the other and C2
        nets = self.nets(self.crystal("Device:Crystal_GND24"))
        ground = frozenset({"C1.2", "C2.2", "Y1.2", "Y1.4", "GND"})
        self.assertIn(ground, nets)
        rest = sorted(sorted(n) for n in nets - {ground})
        self.assertEqual([[m for m in n if m[0] != "Y"] for n in rest], [["C1.1", "U1.3"], ["C2.1", "U1.4"]])
        self.assertEqual(sorted(m for n in rest for m in n if m[0] == "Y"), ["Y1.1", "Y1.3"])

    def test_crystal_with_a_case_pin_on_top(self):
        nets = self.nets(self.crystal("Device:Crystal_Case"))
        self.assertTrue(any({"Y1.2", "Y1.4", "GND"} <= n for n in nets), sorted(map(sorted, nets)))


class Lint(Base):
    def rules(self, prj):
        return {f[1] for f in schcheck.lint(schcheck.load(prj.save()))}

    def clean(self):
        prj = self.project()
        s = prj.root
        blocks.caps(s, (40, 40), [("C1", ("100n", {"mpn": "X1"})), ("C2", ("100n", {"mpn": "X2"}))], rail="+3V3", pitch=12)
        return prj

    def test_clean_drawing_has_no_findings(self):
        self.assertEqual(schcheck.lint(schcheck.load(self.clean().save())), [])

    def test_four_way_junction(self):
        prj = self.clean()
        s = prj.root
        s.wire((100, 100), (120, 100))
        s.wire((110, 90), (110, 100))
        s.wire((110, 100), (110, 110))
        self.assertIn("4-way-junction", self.rules(prj))

    def test_wire_through_a_part(self):
        prj = self.clean()
        r = prj.root.part("R1", "Device:R", (100, 100), "1k", fp="a:b", mpn="x")
        prj.root.wire((r.at[0] - 8, r.at[1]), (r.at[0] + 8, r.at[1]))
        self.assertIn("wire-through-part", self.rules(prj))

    def test_overlapping_texts(self):
        prj = self.clean()
        prj.root.text("a long heading", (100, 100))
        prj.root.text("another heading", (102, 100))
        self.assertIn("text-overlap", self.rules(prj))

    def test_overlapping_parts(self):
        prj = self.clean()
        for ref in ("R1", "R2"):
            prj.root.part(ref, "Device:R", (100, 100), "1k", fp="a:b", mpn="x")
        self.assertIn("parts-overlap", self.rules(prj))

    def test_pins_among_the_pins_of_another_part(self):
        for x, y, crowded in ((101, 105, True), (100, 106, False), (104, 100, False)):      # beside, end to end, apart
            prj = self.clean()
            prj.root.part("R1", "Device:R", (100, 100), "1k", fp="a:b", mpn="x")
            prj.root.part("R2", "Device:R", (x, y), "1k", fp="a:b", mpn="x")
            self.assertEqual("parts-overlap" in self.rules(prj), crowded, (x, y))

    def test_labels_instead_of_wires_in_a_frame(self):
        def rules(n):
            prj = self.clean()
            s = prj.root
            s.block("Function", 80, 80, 60, 40)
            for i in range(3):
                r = s.part("R%d" % i, "Device:R", (90 + 15 * i, 100), "1k", fp="a:b", mpn="x")
                s.label("A" if i < n else "B", r["1"], stub=3)
            return self.rules(prj)
        self.assertIn("labels-in-block", rules(3))
        self.assertNotIn("labels-in-block", rules(2))

    def test_frame_over_the_title_block(self):
        prj = self.clean()
        w, h = schcheck.load(prj.save()).page
        prj.root.block("Low", w - 60, h - 50, 40, 30)
        self.assertIn("block-on-title", self.rules(prj))

    def test_nobody_buys_a_test_point(self):
        s = self.project().root
        for ref, lib_id, kw, bought in (("R1", "Device:R", {}, True), ("R2", "Device:R", {"in_bom": False}, False)):
            self.assertEqual(s.part(ref, lib_id, (50, 50), "1k", **kw).in_bom, bought)
        s.lib_symbols["Connector:TestPoint"] = s.lib_symbols["Device:R"]
        self.assertFalse(s.part("TP1", "Connector:TestPoint", (70, 50)).in_bom)

    def test_part_without_footprint_and_part_number(self):
        prj = self.clean()
        prj.root.part("R1", "Device:R", (100, 100), "1k")
        found = {f[1]: f[2] for f in schcheck.lint(schcheck.load(prj.save()))}
        self.assertIn("R1", found["no-footprint"])
        self.assertIn("R1", found["no-part-number"])

    def test_part_off_the_page_and_off_grid(self):
        prj = self.clean()
        prj.root.part("R1", "Device:R", (2, 100.25), "1k", fp="a:b", mpn="x")
        self.assertLessEqual({"outside-page", "off-grid"}, self.rules(prj))


class Compare(unittest.TestCase):
    def test_stated_nets_against_netlist(self):
        nets = {"/SDA": [("U1", "1", ""), ("R1", "2", "")], "GND": [("C1", "2", "")]}
        self.assertEqual(schcheck.compare(nets, {"SDA": {"U1.1", "R1.2"}}), [])
        self.assertEqual(schcheck.compare(nets, {"GND": {"C1.2", "C2.2", "C10.2"}, "SCL": {"U1.2"}}),
                         ["net GND misses C2.2 C10.2", "net SCL does not exist"])


if __name__ == "__main__":
    unittest.main()
