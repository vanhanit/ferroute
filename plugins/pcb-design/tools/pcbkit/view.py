# SPDX-License-Identifier: AGPL-3.0-only
"""Turns schematics and boards into PNG pictures that can be looked at."""
import shutil
import subprocess
import tempfile
from pathlib import Path

from . import kicad

G = 1.27


def _pdf_to_png(pdf, stem, dpi, crop_mm):
    """Rasterises with the first tool that is installed; returns the written files."""
    if shutil.which("pdftoppm"):
        cmd = ["pdftoppm", "-png", "-r", str(dpi)]
        if crop_mm:
            k = dpi / 25.4
            cmd += ["-x", str(int(crop_mm[0] * k)), "-y", str(int(crop_mm[1] * k)),
                    "-W", str(int(crop_mm[2] * k)), "-H", str(int(crop_mm[3] * k))]
        subprocess.run(cmd + [str(pdf), str(stem)], check=True)
    elif shutil.which("mutool"):
        subprocess.run(["mutool", "draw", "-r", str(dpi), "-o", "%s-%%d.png" % stem, str(pdf)], check=True)
    elif shutil.which("magick") or shutil.which("convert"):
        subprocess.run([shutil.which("magick") or "convert", "-density", str(dpi), str(pdf), "%s-%%d.png" % stem], check=True)
    else:
        out = Path("%s.pdf" % stem)
        shutil.copy(pdf, out)
        print("no PDF rasteriser (install poppler-utils for pdftoppm); wrote the PDF")
        return [out]
    return sorted(p for p in Path(stem).parent.glob(Path(stem).name + "-*.png") if p.stem[len(Path(stem).name) + 1:].isdigit())


def schematic(path, out=None, dpi=None, zoom=None):
    """PNG per sheet; zoom = (x, y, w, h) in grid steps shows one area of every sheet."""
    path = Path(path)
    out = Path(out or path.with_suffix(""))
    dpi = dpi or (200 if zoom else 130)
    for old in out.parent.glob(out.name + "-*.png"):
        if old.stem[len(out.name) + 1:].isdigit():      # sheets of the last run, not the board's pictures
            old.unlink()
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        rel = Path(tmp).name + "/s.pdf"
        kicad.run_cli(["sch", "export", "pdf", "-o", rel, path.name], cwd=path.parent)
        return _pdf_to_png(path.parent / rel, out, dpi, [v * G for v in zoom] if zoom else None)


def board(path, out=None, layers="F.Mask,F.Cu,F.Fab,F.CrtYd,F.SilkS,Edge.Cuts", dpi=None, rats=None, zoom=None, bottom=False):
    """PNG of the named layers, cropped to the board. `rats` draws the open links as thin lines.

    The bottom is seen through the board, not mirrored, so that coordinates stay the same.
    """
    from .board import Board, Q
    path = Path(path)
    out = Path(out or "%s-%s.png" % (path.with_suffix(""), "bottom" if bottom else "top"))
    out = out if out.suffix == ".png" else out.with_name(out.name + ".png")
    b = Board(path)
    ox, oy = b.origin
    xs, ys = [p[0] for p in b.outline], [p[1] for p in b.outline]
    x, y, w, h = zoom or (-3, -3, max(xs) - ox + 6, max(ys) - oy + 6)
    if rats:
        for edges in rats.values():
            for p, q, d in edges:
                if d > 0.01:
                    b.add(["gr_line", ["start", *p.at], ["end", *q.at], ["stroke", ["width", 0.06], ["type", "solid"]], ["layer", Q("User.1")]])
        layers += ",User.1"
    dpi = dpi or max(100, min(1200, int(1500 / max(w, h) * 25.4)))
    for f in b.fps:                     # values and the second reference only hide the pads
        f.node[:] = [n for n in f.node if not (isinstance(n, list) and (n[0] == "fp_text" or n[:2] == ["property", "Value"]))]
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        b.save(Path(tmp) / "v.kicad_pcb")
        args = ["pcb", "export", "pdf", "-o", "v.pdf", "-l", layers, "--mode-single"]
        kicad.run_cli(args + ["v.kicad_pcb"], cwd=tmp)
        made = _pdf_to_png(Path(tmp) / "v.pdf", Path(tmp) / "v", dpi, (ox + x, oy + y, w, h))
        shutil.copy(made[0], out)
    return out


def render3d(path, out=None, side="top"):
    path = Path(path)
    out = Path(out or "%s-3d-%s.png" % (path.with_suffix(""), side)).resolve()
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        rel = Path(tmp).name + "/r.png"
        kicad.run_cli(["pcb", "render", "--side", side, "--background", "opaque", "-w", "1600", "--height", "1200",
                       "--quality", "basic", "-o", rel, path.name], cwd=path.parent)
        shutil.copy(path.parent / rel, out)
    return out
