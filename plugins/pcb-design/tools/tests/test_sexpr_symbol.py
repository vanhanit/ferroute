# SPDX-License-Identifier: AGPL-3.0-only
import unittest

import fixtures
from pcbkit import kicad, sexpr, symbol
from pcbkit.sexpr import Q


class SExpr(unittest.TestCase):
    def test_parse_keeps_quoting_apart(self):
        tree = sexpr.parse('(a b "c d" (e 1.5) "")')
        self.assertEqual(tree, ["a", "b", "c d", ["e", "1.5"], ""])
        self.assertNotIsInstance(tree[1], Q)
        self.assertIsInstance(tree[2], Q)
        self.assertIsInstance(tree[4], Q)

    def test_escapes(self):
        tree = sexpr.parse(r'(t "say \"hi\"" "a\\b" "line1\nline2" "(not) a list")')
        self.assertEqual(tree[1:], ['say "hi"', "a\\b", "line1\nline2", "(not) a list"])
        self.assertEqual(sexpr.dump(["t", Q('x"y\\z\nw')]), '(t "x\\"y\\\\z\\nw")')

    def test_round_trip_is_stable(self):
        text = '(kicad_sch\n\t(version 20260306)\n\t(paper "A4")\n\t(wire\n\t\t(pts\n\t\t\t(xy 1 2) (xy 3 4)\n\t\t)\n\t)\n)'
        self.assertEqual(sexpr.dump(sexpr.parse(text)), text)

    def test_numbers_and_booleans(self):
        self.assertEqual(sexpr.dump(["a", 1.27, -0.0, 2.0, 0.1234567, True, False, 3]), "(a 1.27 0 2 0.123457 yes no 3)")

    def test_unbalanced_and_stray(self):
        for bad in ("(a (b)", ")", "a", "", "(a))x"[4:]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                sexpr.parse(bad)

    def test_find_value_flag(self):
        node = ["n", ["at", "1", "2"], ["pin", "a"], ["pin", "b"], ["hide", "no"], "locked", ["empty"]]
        self.assertEqual(sexpr.find(node, "pin"), ["pin", "a"])
        self.assertIsNone(sexpr.find(node, "size"))
        self.assertEqual(sexpr.find_all(node, "pin"), [["pin", "a"], ["pin", "b"]])
        self.assertEqual(sexpr.value(node, "at"), "1")
        self.assertEqual(sexpr.value(node, "empty", 7), 7)
        self.assertEqual(sexpr.value(node, "size", 7), 7)
        self.assertFalse(sexpr.flag(node, "hide"))
        self.assertTrue(sexpr.flag(node, "locked"))
        sexpr.set_value(node, "size", "3")
        self.assertEqual(sexpr.value(node, "size"), "3")


def sheet_pins(m, sym):
    """number -> (place on the sheet, direction away from the body), symbol at the origin."""
    return {p.number: (symbol.place(m, 0, 0, p.x, p.y), symbol.outward(m, p.angle)) for p in symbol.lib_pins(sym)}


class Symbol(unittest.TestCase):
    def setUp(self):
        self.root = fixtures.symbol_project(fixtures.tmpdir(self))
        self.led = kicad.load_symbol("Device:LED", self.root)        # K left, A right

    def test_project_library_is_found(self):
        self.assertEqual(self.led[1], "Device:LED")
        self.assertEqual([(p.number, p.name) for p in symbol.lib_pins(self.led)], [("1", "K"), ("2", "A")])
        with self.assertRaisesRegex(kicad.KicadError, "not found"):
            kicad.load_symbol("Device:Nothing", self.root)

    def test_rotation_is_counter_clockwise_on_the_sheet(self):
        # K points left; each quarter turn counter-clockwise (y down): bottom, right, top
        want = {0: ((-3.81, 0), (-1, 0)), 90: ((0, 3.81), (0, 1)), 180: ((3.81, 0), (1, 0)), 270: ((0, -3.81), (0, -1))}
        for rot, (at, out) in want.items():
            with self.subTest(rot=rot):
                got_at, got_out = sheet_pins(symbol.matrix(rot, None), self.led)["1"]
                self.assertEqual((got_at, got_out), (at, out))

    def test_mirroring(self):
        # mirror y: left-right; mirror x: upside down
        self.assertEqual(sheet_pins(symbol.matrix(0, "y"), self.led)["1"], ((3.81, 0), (1, 0)))
        self.assertEqual(sheet_pins(symbol.matrix(90, "x"), self.led)["1"], ((0, -3.81), (0, -1)))

    def test_body_box_without_pins(self):
        self.assertEqual(symbol.body_box(self.led), (-1.27, -1.27, 1.27, 1.27))
        r = kicad.load_symbol("Device:R", self.root)
        self.assertEqual(symbol.body_box(r), (-1.016, -2.54, 1.016, 2.54))
        self.assertEqual(symbol.box_on_sheet(symbol.matrix(90, None), 10, 20, symbol.body_box(r)), (7.46, 18.984, 12.54, 21.016))

    def test_extends_takes_body_and_pins_from_the_parent(self):
        child = '\t(symbol "R_Big"\n\t\t(extends "R")\n\t\t(property "Value" "big" (at 0 0 0))\n\t)'
        path = self.root / "Device.kicad_sym"
        (self.root / "ext.kicad_sym").write_text(path.read_text().rstrip()[:-1] + child + "\n)\n")
        (self.root / "sym-lib-table").write_text('(sym_lib_table (lib (name "ext") (uri "${KIPRJMOD}/ext.kicad_sym")))')
        s = kicad.load_symbol("ext:R_Big", self.root)
        self.assertEqual(sexpr.props(s)["Value"], "big")
        self.assertEqual(sexpr.props(s)["Reference"], "R")
        self.assertEqual([p.number for p in symbol.lib_pins(s)], ["1", "2"])
        self.assertEqual([str(x[1]) for x in sexpr.find_all(s, "symbol")], ["R_Big_0_1", "R_Big_1_1"])


if __name__ == "__main__":
    unittest.main()
