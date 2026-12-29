# SPDX-License-Identifier: AGPL-3.0-only
"""With KiCad's own libraries and command line (native or in Docker); skipped where neither is there."""
import contextlib
import io
import shutil
import subprocess
import unittest

from fixtures import tmpdir
from pcbkit import blocks, board, kicad, sch, schcheck


def available():
    if kicad.cli_path():
        return True
    return bool(shutil.which("docker")) and subprocess.run(["docker", "image", "inspect", kicad.IMAGE], capture_output=True).returncode == 0


@unittest.skipUnless(available(), "no kicad-cli, neither native nor in Docker")
class RealKiCad(unittest.TestCase):
    def test_drawing_passes_erc_and_becomes_a_board(self):
        prj = sch.Project(tmpdir(self) / "t")
        s = prj.root
        blocks.caps(s, (40, 40), [("C1", "1u"), ("C2", "100n")], rail="+3V3")
        s.flag(s.wire((40, 40), (36, 40)))
        r = s.part("R1", "Device:R", (80, 40), "1k", pin="1", fp="Resistor_SMD:R_0402_1005Metric")
        s.power("+3V3", r["1"])
        s.gnd(r["2"])
        s.flag(s.gnd(sch.P(100, 40)))
        prj.expect("GND", "C1.2 C2.2 R1.2")
        prj.expect("+3V3", "C1.1 C2.1 R1.1")
        path = prj.save()
        found = [(sev, t, m) for sev, t, m in schcheck.erc(path) if sev == "error"]
        self.assertEqual(found, [])
        nets, comps = schcheck.netlist(path)
        self.assertEqual(schcheck.compare(nets, prj.expected), [])
        self.assertEqual(sorted(comps), ["C1", "C2", "R1"])

        pcb = path.with_suffix(".kicad_pcb")
        with contextlib.redirect_stdout(io.StringIO()):
            log = board.sync(path, pcb, {"size_mm": [30, 20]})
        self.assertIn("added 3 parts beside the outline: C1 C2 R1", log)
        b = board.Board(pcb)
        self.assertEqual({(f.ref, p.number): p.net for f in b.fps for p in f.pads},
                         {("C1", "1"): "+3V3", ("C1", "2"): "GND", ("C2", "1"): "+3V3", ("C2", "2"): "GND",
                          ("R1", "1"): "+3V3", ("R1", "2"): "GND"})



if __name__ == "__main__":
    unittest.main()
