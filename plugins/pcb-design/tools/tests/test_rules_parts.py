# SPDX-License-Identifier: AGPL-3.0-only
import contextlib
import datetime
import io
import json
import tomllib
import unittest
from unittest import mock

import fixtures
from pcbkit import cli, kicad, parts, rules


class RealNames(unittest.TestCase):
    NETS = ["/USB_D+", "/USB_D-", "/eth/TXP", "/eth/TXN", "/SPI_CLK", "GND"]

    def test_globs_and_slashes(self):
        cfg = {"class": [{"name": "usb", "pairs": [["USB_D+", "USB_D-"]]}, {"name": "f", "nets": ["SPI_*", "TXP", "/TXN", "GND", "NOPE"]}],
               "loop": [{"out": ["SPI_CLK"], "back": ["GND"]}]}
        got, lost = rules.real_names(cfg, self.NETS)
        self.assertEqual(got["class"][0]["pairs"], [["/USB_D+", "/USB_D-"]])
        self.assertEqual(got["class"][1]["nets"], ["/SPI_CLK", "/eth/TXP", "/eth/TXN", "GND", "NOPE"])
        self.assertEqual(got["loop"][0], {"out": ["/SPI_CLK"], "back": ["GND"]})
        self.assertEqual(lost, ["NOPE"])
        self.assertEqual(cfg["class"][1]["nets"][0], "SPI_*")       # the caller's data stays


class Classes(unittest.TestCase):
    def test_width_from_current(self):
        classes, _, _ = rules.resolve({"class": [{"name": "pwr", "nets": ["VCC"], "current_a": 1.0}]})
        # IPC-2221, 1 A, +10 K, 35 um outer copper: 0.3004 mm, rounded up to 0.01
        self.assertEqual(classes[1]["track"], 0.31)
        self.assertEqual(classes[0]["track"], 0.2)

    def test_current_never_narrows_and_voltage_widens_clearance(self):
        classes, _, _ = rules.resolve({"class": [{"name": "a", "current_a": 0.1, "track": 0.5}, {"name": "hv", "voltage": 300}]})
        self.assertEqual(classes[1]["track"], 0.5)
        self.assertGreater(classes[2]["clearance"], classes[0]["clearance"])

    def test_a_class_narrower_than_default_is_named(self):
        cfg = {"fab": "standard", "stackup": "2l-1.6", "track": 0.2, "class": [{"name": "P", "nets": ["VCC"], "track": 0.15},
                                                                               {"name": "W", "nets": ["VDD"], "track": 0.4}]}
        _, p, w = rules.resolve(cfg)[0]
        self.assertIn("narrower than Default", " ".join(p["why"]))
        self.assertNotIn("narrower", " ".join(w["why"]))

    def test_below_the_fab_is_refused(self):
        with self.assertRaisesRegex(rules.BoardError, "below the fab"):
            rules.resolve({"class": [{"name": "thin", "track": 0.1}]})

    def test_dru_for_a_pair(self):
        classes, _, _ = rules.resolve({"class": [{"name": "usb", "pairs": [["/USB_D+", "/USB_D-"]], "gap": 0.15, "track": 0.2,
                                                  "skew_mm": 0.5, "length_max_mm": 40, "max_vias": 2}]})
        text = rules.kicad_dru(classes)
        self.assertIn("(constraint diff_pair_gap (min 0.15mm) (opt 0.15mm))", text)
        self.assertIn("(condition \"A.hasNetclass('usb') && A.inDiffPair('*')\")", text)
        self.assertIn("(condition \"A.NetName == '/USB_D+' || A.NetName == '/USB_D-'\")\n\t(constraint skew (max 0.5mm))", text)
        self.assertIn("(constraint length (max 40mm))", text)
        self.assertIn("(constraint via_count (max 2))", text)
        self.assertEqual(text.count("("), text.count(")"))

    def test_skew_rule_name_keeps_the_start_of_the_net_name(self):
        classes, _, _ = rules.resolve({"class": [{"name": "pcie", "pairs": [["/PCIE_P", "/PCIE_N"]], "gap": 0.2, "skew_mm": 0.1}]})
        self.assertIn('(rule "pcie skew PCIE"', rules.kicad_dru(classes))


class Files(unittest.TestCase):
    def test_kicad_pro_keeps_what_it_does_not_know(self):
        path = fixtures.tmpdir(self) / "a.kicad_pro"
        path.write_text(json.dumps({"meta": {"filename": "a.kicad_pro", "version": 3}, "erc": {"mine": 1},
                                    "board": {"ipc2581": {"x": 2}, "design_settings": {"rules": {"max_error": 0.01}, "defaults": {"y": 3}}},
                                    "net_settings": {"classes": [{"name": "old"}], "net_colors": {"GND": "red"}}}))
        classes, fab, _ = rules.resolve({"class": [{"name": "pwr", "nets": ["VCC"], "track": 0.4}]})
        rules.kicad_pro(path, classes, fab, {})
        d = json.loads(path.read_text())
        self.assertEqual((d["erc"], d["board"]["ipc2581"], d["board"]["design_settings"]["defaults"]), ({"mine": 1}, {"x": 2}, {"y": 3}))
        self.assertEqual(d["board"]["design_settings"]["rules"]["max_error"], 0.01)
        self.assertEqual(d["board"]["design_settings"]["rules"]["min_track_width"], 0.15)
        self.assertEqual(d["net_settings"]["net_colors"], {"GND": "red"})
        self.assertEqual([c["name"] for c in d["net_settings"]["classes"]], ["Default", "pwr"])
        self.assertEqual(d["net_settings"]["netclass_patterns"], [{"netclass": "pwr", "pattern": "VCC"}])

    def test_write_makes_the_three_files(self):
        base = fixtures.tmpdir(self) / "b"
        report = rules.write({"class": [{"name": "usb", "pairs": [["D+", "D-"]], "gap": 0.2, "max_vias": 2}]}, base)
        self.assertIn("usb", "\n".join(report))
        toml = tomllib.loads(base.with_suffix(".rules.toml").read_text())
        self.assertEqual(toml["pair"][0]["nets"], ["D+", "D-"])
        self.assertEqual((toml["pair"][0]["gap_mm"], toml["net"][0]["max_vias"]), (0.2, 2))
        self.assertTrue(base.with_suffix(".kicad_pro").exists() and base.with_suffix(".kicad_dru").exists())


class Parts(unittest.TestCase):
    TODAY = datetime.date(2026, 6, 30)

    def good(self, **kw):
        return dict({"mpn": "X", "price": 0.1, "checked": datetime.date(2026, 6, 20), "stock": 10000}, **kw)

    def codes(self, p, **kw):
        found, _, _ = parts.check({"a": p}, today=self.TODAY, **kw)
        return {code: (level, text) for level, code, text in found}

    def test_nothing_to_say(self):
        self.assertEqual(self.codes(self.good()), {})

    def test_missing_order_number_and_price(self):
        found = self.codes({})
        self.assertEqual(found["no-mpn"][0], "E")
        self.assertIn("no-price", found)
        self.assertNotIn("no-mpn", self.codes(self.good(mpn="", lcsc="C1")))

    def test_old_price_after_30_days(self):
        self.assertNotIn("old-price", self.codes(self.good(checked="2026-05-31")))      # 30 days
        self.assertIn("old-price", self.codes(self.good(checked="2026-05-30")))         # 31 days
        p = self.good()
        del p["checked"]
        self.assertIn("no date", self.codes(p)["old-price"][1])

    def test_stock_below_three_times_the_need(self):
        self.assertNotIn("stock", self.codes(self.good(qty=4, stock=1200), boards=100))
        self.assertIn("400 needed", self.codes(self.good(qty=4, stock=1199), boards=100)["stock"][1])

    def test_status(self):
        for status in ("NRND", "Obsolete", "EOL"):
            self.assertEqual(self.codes(self.good(status=status))["status"][0], "E")
        self.assertNotIn("status", self.codes(self.good(status="active")))

    def test_second_source_and_reason_only_for_real_choices(self):
        self.assertIn("no-alternative", self.codes(self.good(symbol="Regulator:LDO")))
        self.assertNotIn("no-alternative", self.codes(self.good(symbol="Device:R")))

    def test_cost_with_feeder_fee(self):
        stock = {"r": self.good(price=0.01, qty=10, **{"class": "extended"}), "u": self.good(price=2.0, qty=1),
                 "x": self.good(qty=1, price=None, **{"class": "Extended"})}
        _, cost, extended = parts.check(stock, boards=100, today=self.TODAY, setup_extended=3.0)
        self.assertEqual(extended, 2)
        self.assertAlmostEqual(cost, 10 * 0.01 + 2.0 + 2 * 3.0 / 100)

    def test_quantities_come_from_the_bom(self):
        stock = {"a": self.good(mpn="A"), "b": self.good(mpn="", lcsc="C7"), "c": self.good(mpn="C"), "d": self.good(mpn="D")}
        rows = [{"mpn": "A", "lcsc": "", "refs": ["R1", "R2"], "dnp": False}, {"mpn": "", "lcsc": "C7", "refs": ["C1"], "dnp": False},
                {"mpn": "C", "lcsc": "", "refs": ["U1"], "dnp": True}]
        self.assertEqual(parts.quantities(stock, rows), {"a": 2, "b": 1, "c": None, "d": 0})      # c is drawn but not fitted
        found, cost, _ = parts.check(stock, rows=rows, today=self.TODAY)
        self.assertAlmostEqual(cost, 0.3)
        self.assertEqual([(c, t.split(": ")[1]) for _, c, t in found], [("unused", "d")])

    def test_load_rejects_loose_keys(self):
        path = fixtures.tmpdir(self) / "p.toml"
        path.write_text('oops = 1\n[r]\nmpn = "x"\n')
        with self.assertRaisesRegex(ValueError, "oops"):
            parts.load(path)


class RouteCheck(unittest.TestCase):
    def run_check(self, ferroute):
        base = fixtures.make_board(self).path.with_suffix("")
        out = io.StringIO()
        with mock.patch("pcbkit.routed.drc", return_value=([], [], [])), \
                mock.patch("pcbkit.routed.ferroute_check", side_effect=ferroute), contextlib.redirect_stdout(out):
            code = cli.main(["route", "check", str(base)])
        return code, out.getvalue()

    def test_a_board_that_ferroute_has_not_seen_is_not_ok(self):
        code, text = self.run_check(kicad.KicadError("ferroute not found"))
        self.assertEqual(code, 2)
        self.assertIn("FERROUTE CHECK not run: ferroute not found", text)
        self.assertIn("RESULT: INCOMPLETE", text)

    def test_ends_that_lead_nowhere_are_shown_but_not_every_count(self):
        said = "t: 0 errors\nquality: acute 1 loose-end 1\n  loose-end: A on F.Cu at (1.000, 2.000) mm\n  acute: B on F.Cu"
        code, text = self.run_check(lambda *_: ([], said))
        self.assertEqual(code, 0)
        self.assertIn("traces that end in nothing: A on F.Cu at (1.000, 2.000) mm", text)
        self.assertIn("RESULT: OK", text)
        self.assertNotIn("acute", text)


class Release(unittest.TestCase):
    def run_release(self, severity, *extra):
        base = fixtures.make_board(self).path.with_suffix("")
        result = [{"severity": severity, "type": "clearance", "description": "too near", "items": []}], [], []
        out = io.StringIO()
        with mock.patch("pcbkit.routed.drc", return_value=result), mock.patch("pcbkit.release.release", return_value=[]) as write, \
                contextlib.redirect_stdout(out):
            code = cli.main(["release", str(base), *extra])
        return code, write.called, out.getvalue()

    def test_errors_stop_the_files(self):
        code, written, text = self.run_release("error")
        self.assertEqual((code, written), (1, False))
        self.assertIn("ERROR clearance x1", text)
        self.assertEqual(self.run_release("warning")[:2], (0, True))
        self.assertEqual(self.run_release("error", "--force")[:2], (0, True))


if __name__ == "__main__":
    unittest.main()
