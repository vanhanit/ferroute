# SPDX-License-Identifier: AGPL-3.0-only
import contextlib
import io
import json
import math
import unittest

from pcbkit import calc


def run(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stderr(err):
        code = calc.main(list(argv), out)
    return code, out.getvalue(), err.getvalue()


class Track(unittest.TestCase):
    def test_ipc2221_one_amp(self):
        r = calc.track(current=1.0, rise=10.0)
        self.assertAlmostEqual(r["width_mm"], 0.300, delta=0.005)
        self.assertEqual(r["router_width_mm"], 0.31)

    def test_models_and_layers(self):
        outer = calc.track(current=1.0)["width_mm"]
        inner = calc.track(current=1.0, layer="inner")["width_mm"]
        fit = calc.track(current=1.0, model="2152")["width_mm"]
        self.assertGreaterEqual(inner, 2 * fit)
        self.assertLess(abs(fit / outer - 1), 0.10)

    def test_inverse_and_drop(self):
        w = calc.track(current=2.0)["width_mm"]
        r = calc.track(width=w, current=2.0, length=100.0)
        self.assertAlmostEqual(r["current_a"], 2.0, places=6)
        ohm = 1.72e-8 * (1 + 0.00393 * 15) * 0.1 / (w * 1e-3 * 35e-6)
        self.assertAlmostEqual(r["resistance_ohm"], ohm)
        self.assertAlmostEqual(r["drop_v"], 2 * ohm)
        self.assertAlmostEqual(r["loss_w"], 4 * ohm)


class Via(unittest.TestCase):
    def test_numbers(self):
        r = calc.via(current=5.0)
        self.assertEqual(r["vias_needed"], math.ceil(5.0 / r["amps_per_via"]))
        self.assertAlmostEqual(r["inductance_nh"], 0.2 * 1.6 * (math.log(4 * 1.6 / 0.3) + 1))
        area = math.pi * 0.32e-3 * 0.02e-3
        self.assertAlmostEqual(r["thermal_k_per_w"], 1.6e-3 / (390 * area))

    def test_thermal_vias(self):
        one = calc.thermal_vias(n=1)["k_per_w"]
        self.assertAlmostEqual(calc.thermal_vias(n=9)["k_per_w"], one / 9)


class Impedance(unittest.TestCase):
    def test_wheeler_air_microstrip(self):
        # validation.rs: microstrip_air_vs_wheeler, +-0.5 %.
        z = calc.impedance(type="microstrip", width=0.2, h=0.2, t=0, er=1.0)["z_ohm"]
        self.assertLess(abs(z / (60 * math.log(8 + 0.25)) - 1), 0.005)

    def test_saturn_page_11_pair(self):
        # validation.rs: coupled_microstrip_vs_saturn_page_11.
        r = calc.impedance(type="diff-microstrip", width=0.254, gap=0.127, h=0.381,
                           t=53.34, er=4.6)
        self.assertLess(abs(r["z_ohm"] / 100.979 - 1), 0.12)
        self.assertLess(abs(r["z_odd_ohm"] / 50.490 - 1), 0.12)
        self.assertLess(abs(r["z_even_ohm"] / 118.971 - 1), 0.15)

    def test_cpw_abramowitz_stegun(self):
        # validation.rs: cpw_vs_closed_form_and_limits (k = 0.5).
        r = calc.impedance(type="cpwg", width=0.3, gap=0.15, t=0, er=4.3)
        want = 30 * math.pi / math.sqrt(2.65) * 2.156516 / 1.685750
        self.assertLess(abs(r["z_ohm"] / want - 1), 1e-4)

    def test_stripline_near_cohn_exact(self):
        r = calc.impedance(type="stripline", width=1.0, b=1.0, t=0, er=4.3)
        k = 1 / math.cosh(math.pi / 2)
        exact = 30 * math.pi / math.sqrt(4.3) / calc._k_ratio(k, math.sqrt(1 - k * k))
        self.assertLess(abs(r["z_ohm"] / exact - 1), 0.01)
        self.assertAlmostEqual(r["er_eff"], 4.3)
        self.assertAlmostEqual(r["delay_ps_mm"], math.sqrt(4.3) / 0.299792458)

    def test_diff_stripline_limits(self):
        far = calc.impedance(type="diff-stripline", width=0.15, gap=10, b=0.5, t=0)
        one = calc.impedance(type="stripline", width=0.15, b=0.5, t=0)
        self.assertLess(abs(far["z_ohm"] / (2 * one["z_ohm"]) - 1), 0.02)

    def test_round_trips(self):
        cases = [
            dict(type="microstrip", h=0.2, target=50),
            dict(type="stripline", b=0.5, target=50),
            dict(type="cpwg", h=0.2, gap=0.15, target=50),
            dict(type="diff-microstrip", h=0.2, gap=0.15, target=90),
            dict(type="diff-stripline", b=0.5, gap=0.15, target=100),
        ]
        for c in cases:
            with self.subTest(c["type"]):
                w = calc.impedance(**c)["width_mm"]
                args = {k: v for k, v in c.items() if k != "target"}
                z = calc.impedance(width=w, **args)["z_ohm"]
                self.assertLess(abs(z / c["target"] - 1), 0.005)

    def test_unattainable(self):
        with self.assertRaises(ValueError):
            calc.impedance(type="microstrip", h=0.2, target=1000)


class Crystal(unittest.TestCase):
    def test_capacitors(self):
        r = calc.crystal(cl=18, stray=5, esr=40, f=8)
        self.assertAlmostEqual(r["c_ideal_pf"], 26.0)
        self.assertEqual(r["c_pf"], 27.0)
        self.assertAlmostEqual(r["cl_actual_pf"], 18.5)

    def test_gm_margin_ppm_drive(self):
        r = calc.crystal(cl=10, esr=60, f=8, c0=7, gm=5, cm=5, vpp=1.0)
        gmc = 4 * 60 * (2 * math.pi * 8e6) ** 2 * (17e-12) ** 2 * 1e3
        self.assertAlmostEqual(r["gm_crit_ma_v"], gmc)
        self.assertTrue(r["gm_ok"])
        actual = r["cl_actual_pf"]
        ppm = 5e-3 / 2 * (1 / (7 + actual) - 1 / 17) * 1e6
        self.assertAlmostEqual(r["freq_error_ppm"], ppm)
        ctot = (r["c_pf"] + 2) * 1e-12
        dl = 60 * (math.pi * 8e6 * ctot) ** 2 / 2 * 1e6
        self.assertAlmostEqual(r["drive_uw"], dl)

    def test_gm_crit_max(self):
        r = calc.crystal(cl=18, esr=200, f=16, gm_crit_max=0.5)
        self.assertFalse(r["gm_ok"])


class Dividers(unittest.TestCase):
    def test_feedback(self):
        r = calc.divider(vout=3.3, vref=0.8, series="E96", total=100e3, vref_tol=1)
        self.assertEqual(len(r["pairs"]), 3)
        best = r["pairs"][0]
        self.assertAlmostEqual(best["vout_v"], 0.8 * (1 + best["r_top"] / best["r_bottom"]))
        self.assertLess(abs(best["vout_v"] / 3.3 - 1), 0.006)
        self.assertLess(best["vout_min_v"], best["vout_v"])
        self.assertGreater(best["vout_max_v"], best["vout_v"])

    def test_plain_with_bottom_range(self):
        r = calc.divider(vout=1.5, vin=3.0, bottom=(10e3, 20e3))
        for p in r["pairs"]:
            self.assertEqual(p["r_top"], p["r_bottom"])
            self.assertTrue(10e3 <= p["r_bottom"] <= 20e3)

    def test_needs_one_source(self):
        with self.assertRaises(ValueError):
            calc.divider(vout=1.0)


class Converters(unittest.TestCase):
    def test_buck(self):
        r = calc.buck(vin_min=10, vin_max=14, vout=5, iout=2, fsw=500)
        d = 5 / 14
        ideal = (14 - 5) * d / (500e3 * 0.6)
        self.assertAlmostEqual(r["l_ideal_uh"], ideal * 1e6)
        self.assertEqual(r["l_uh"], 15.0)
        di = 9 * d / (500e3 * 15e-6)
        self.assertAlmostEqual(r["i_peak_a"], 2 + di / 2)
        self.assertAlmostEqual(r["cin_rms_a"], 2 * 0.5)
        self.assertAlmostEqual(r["cout_ripple_uf"], di / (8 * 500e3 * 0.02) * 1e6)

    def test_boost(self):
        r = calc.boost(vin_min=3, vin_max=4.2, vout=5, iout=1, fsw=1000, istep=0.5)
        self.assertAlmostEqual(r["duty_max"], 0.4)
        self.assertAlmostEqual(r["cout_rms_a"], math.sqrt(0.4 / 0.6))
        self.assertGreater(r["i_peak_a"], 1 / 0.6)
        self.assertGreater(r["cout_step_uf"], 0)

    def test_ldo(self):
        r = calc.ldo(vin=5, vout=3.3, iout=0.5, theta_ja=60)
        self.assertAlmostEqual(r["loss_w"], 0.85)
        self.assertAlmostEqual(r["tj_c"], 91.0)
        self.assertAlmostEqual(r["iout_max_a"], 85 / 60 / 1.7)


class Small(unittest.TestCase):
    def test_rc(self):
        r = calc.rc(r=10e3, c=100e-9)
        self.assertAlmostEqual(r["f_hz"], 1 / (2 * math.pi * 1e-3))
        self.assertAlmostEqual(calc.rc(f=r["f_hz"], c=100e-9)["r_ohm"], 10e3)
        with self.assertRaises(ValueError):
            calc.rc(r=1.0)

    def test_led(self):
        r = calc.led(v=5, vf=2, i=10)
        self.assertEqual(r["r_ohm"], 300.0)
        self.assertEqual(r["package"], "0603")

    def test_i2c(self):
        r = calc.i2c(vdd=3.3, cbus=100, speed=400)
        self.assertAlmostEqual(r["r_min_ohm"], 2.9 / 3e-3)
        self.assertAlmostEqual(r["r_max_ohm"], 300e-9 / (0.8473 * 100e-12))
        self.assertTrue(r["r_min_ohm"] <= r["r_ohm"] <= r["r_max_ohm"])
        self.assertIsNone(calc.i2c(vdd=3.3, cbus=900, speed=400)["r_ohm"])

    def test_lines(self):
        r = calc.critical(rise=1.0, er_eff=3.2)
        self.assertAlmostEqual(r["length_mm"], 1000 / 6 * 0.299792458 / math.sqrt(3.2))
        self.assertAlmostEqual(r["bandwidth_mhz"], 350)
        w = calc.wavelength(f=2400, er_eff=3.2)
        self.assertAlmostEqual(w["stitch_mm"], w["lambda_mm"] / 20)
        mm = calc.skew(ps=10)["mm"]
        self.assertAlmostEqual(calc.skew(mm=mm)["ps"], 10)

    def test_pdn(self):
        self.assertAlmostEqual(calc.pdn(v=1.0, istep=2)["z_target_ohm"], 0.025)
        r = calc.pdn(c=0.1, esl=1, n=4, f=15.9155)
        self.assertAlmostEqual(r["srf_mhz"], 15.9155, places=3)
        self.assertAlmostEqual(r["z_ohm"], 0.0025, places=5)

    def test_spacing(self):
        self.assertEqual(calc.spacing(v=15)["b2_mm"], 0.1)
        self.assertEqual(calc.spacing(v=16)["a6_mm"], 0.25)
        r = calc.spacing(v=600)
        self.assertAlmostEqual(r["b2_mm"], 3.0)
        self.assertAlmostEqual(r["b1_mm"], 0.5)
        self.assertIn("62368", r["warning"])
        self.assertNotIn("warning", calc.spacing(v=42.4))


class ESeries(unittest.TestCase):
    def test_parse_table(self):
        table = {
            "4k7": 4700, "4.7k": 4700, "4R7": 4.7, "0R1": 0.1, "R47": 0.47,
            "100n": 100e-9, "100nF": 100e-9, "22pF": 22e-12, "2u2": 2.2e-6,
            "2.2µH": 2.2e-6, "10M": 10e6, "1m": 1e-3, "8MHz": 8e6,
            "10k 1%": 10e3, "10kOhm": 10e3, "470": 470, "1e-6": 1e-6,
        }
        for text, want in table.items():
            with self.subTest(text):
                self.assertAlmostEqual(calc.parse_value(text) / want, 1.0)
        for bad in ["", "k", "4.7k7", "abc", "nan", "inf"]:
            with self.subTest(bad), self.assertRaises(ValueError):
                calc.parse_value(bad)

    def test_nearest(self):
        self.assertEqual(calc.nearest(26, "E24"), 27.0)
        self.assertEqual(calc.nearest(4990, "E96"), 4990.0)
        self.assertEqual(calc.nearest(9.6, "E6"), 10.0)
        r = calc.eseries(value="4k7", series="E12")
        self.assertEqual((r["below"], r["nearest"], r["above"]), (3900.0, 4700.0, 5600.0))

    def test_round_trips(self):
        for series in ("E6", "E12", "E24", "E96"):
            values = calc.series_values(series)
            self.assertEqual(len(values), int(series[1:]))
            for v in values:
                for scale in (1e-12, 1.0, 1e5):
                    x = v * scale
                    self.assertTrue(math.isclose(calc.nearest(x, series), x))


class Cli(unittest.TestCase):
    ARGV = [
        "track --current 2 --rise 10 --length 50", "via --current 3",
        "impedance --type microstrip --h 0.2 --target 50",
        "impedance --type diff-stripline --b 0.5 --gap 0.15 --width 0.12",
        "crystal --cl 18 --esr 40 --f 8 --gm 10 --cm 5 --vpp 1",
        "divider --vout 3.3 --vref 0.8 --total 100k",
        "divider --vout 1.2 --vin 3.3 --bottom 1k:10k",
        "buck --vin-min 10 --vin-max 14 --vout 3.3 --iout 2 --fsw 500 --istep 1",
        "boost --vin-min 3 --vin-max 4.2 --vout 5 --iout 1 --fsw 1000",
        "ldo --vin 5 --vout 3.3 --iout 0.3 --theta-ja 60", "rc --r 10k --c 100n",
        "led --v 3.3 --vf 2 --i 5", "i2c --vdd 3.3 --cbus 100 --speed 400",
        "critical --rise 1", "wavelength --f 2400", "skew --ps 5",
        "pdn --v 1 --istep 2", "pdn --c 10 --esl 1 --f 1", "spacing --v 60",
        "eseries --value 4k7 --series E24", "thermal-vias --n 9",
    ]

    def test_all_topics_are_terse(self):
        for line in self.ARGV:
            with self.subTest(line):
                code, text, err = run(*line.split())
                self.assertEqual((code, err), (0, ""))
                rows = text.strip().splitlines()
                self.assertTrue(3 <= len(rows) <= 8, text)
                self.assertTrue(rows[-1].startswith("basis:"), text)
                code, text, _ = run(*line.split(), "--json")
                self.assertEqual(code, 0)
                self.assertIn("basis", json.loads(text))

    def test_bad_input(self):
        for line in [
            "", "nope", "track", "track --current -1", "track --current nan",
            "track --current 1 --rise 0", "via --drill 0",
            "impedance --type microstrip --width 0.2",
            "impedance --type microstrip --h 0.2 --width 0.2 --target 50",
            "rc --r x --c 1n", "ldo --vin 3 --vout 5 --iout 1 --theta-ja 50",
            "led --v 2 --vf 3 --i 5", "eseries --value 0", "spacing --v -1",
            "buck --vin-min 3 --vin-max 4 --vout 5 --iout 1 --fsw 500",
        ]:
            with self.subTest(line):
                code, text, err = run(*line.split())
                self.assertEqual(code, 2)
                self.assertEqual(text, "")
                self.assertTrue(err)
                self.assertNotIn("Traceback", err)


if __name__ == "__main__":
    unittest.main()
