# SPDX-License-Identifier: AGPL-3.0-only
"""PCB design calculators (command line: ``calc <topic> [options] [--json]``).

Every topic is a pure function returning a dict; units are named in the keys. The current
and transmission-line models are ports of ``crates/ferroute-board/src/electrical`` and
``constraints.rs``. Lengths are mm and copper thickness um unless a name says otherwise.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys

PI = math.pi
ETA0 = 376.730313668  # free-space wave impedance, ohm
C_MM_PS = 0.299792458  # speed of light, mm/ps
RHO_CU = 1.72e-8  # ohm m at 20 degC
ALPHA_CU = 0.00393  # 1/K
K_CU = 390.0  # W/mK
MIL_MM = 0.0254


def _positive(**values):
    for name, v in values.items():
        if v is None or not math.isfinite(v) or v <= 0:
            raise ValueError(f"{name.replace('_', '-')} must be a positive number")


def _not_negative(**values):
    for name, v in values.items():
        if v is None or not math.isfinite(v) or v < 0:
            raise ValueError(f"{name.replace('_', '-')} must be zero or positive")


def _eng(v, unit=""):
    """4700 -> '4.7k', 2.2e-6 -> '2.2u'."""
    if v == 0:
        return f"0{unit}"
    for scale, prefix in ((1e9, "G"), (1e6, "M"), (1e3, "k"), (1, ""), (1e-3, "m"),
                          (1e-6, "u"), (1e-9, "n")):
        if abs(v) >= scale * 0.9999999:
            return f"{v / scale:.4g}{prefix}{unit}"
    return f"{v / 1e-12:.4g}p{unit}"


# --- E series -------------------------------------------------------------------------

_E24 = (1.0, 1.1, 1.2, 1.3, 1.5, 1.6, 1.8, 2.0, 2.2, 2.4, 2.7, 3.0,
        3.3, 3.6, 3.9, 4.3, 4.7, 5.1, 5.6, 6.2, 6.8, 7.5, 8.2, 9.1)
_SERIES = {
    "E6": _E24[::4],
    "E12": _E24[::2],
    "E24": _E24,
    "E96": tuple(round(10 ** (i / 96), 2) for i in range(96)),
}
_PREFIX = {"": 1.0, "R": 1.0, "k": 1e3, "K": 1e3, "M": 1e6, "G": 1e9, "m": 1e-3,
           "u": 1e-6, "\u00b5": 1e-6, "\u03bc": 1e-6, "n": 1e-9, "p": 1e-12}


def series_values(series):
    """The values of one decade, 1.0 up to (not including) 10."""
    try:
        return _SERIES[series.upper()]
    except KeyError:
        raise ValueError(f"unknown series {series!r} (E6, E12, E24, E96)") from None


def parse_value(text):
    """'4k7', '4.7k', '4R7', '0R1', '2u2', '100nF', '22pF', '10k 1%' -> float."""
    s = re.sub(r"(\u00b1|\+/-)?\s*\d*\.?\d+\s*%", "", str(text)).strip()
    s = re.sub(r"\s+", "", s)
    s = re.sub(r"(?i)meg", "M", s)
    s = re.sub(r"(?i)(ohms?|\u03a9|\u2126|hz|f|h)$", "", s) if not _is_float(s) else s
    if _is_float(s):
        value = float(s)
    elif m := re.fullmatch(r"R(\d+)", s):
        value = float("0." + m[1])
    else:
        m = re.fullmatch(r"(\d+\.?\d*|\.\d+)([RkKMGmunp\u00b5\u03bc]?)(\d*)", s)
        if not m or (m[3] and (not m[2] or "." in m[1])):
            raise ValueError(f"cannot read value {text!r}")
        number = f"{m[1]}.{m[3]}" if m[3] else m[1]
        value = float(number) * _PREFIX[m[2]]
    if not math.isfinite(value):
        raise ValueError(f"cannot read value {text!r}")
    return value


def _is_float(s):
    try:
        float(s)
    except ValueError:
        return False
    return True


def _around(value, series):
    _positive(value=value)
    decade = math.floor(math.log10(value))
    return [float(f"{m * 10.0 ** d:.12g}")
            for d in (decade - 1, decade, decade + 1) for m in series_values(series)]


def nearest(value, series="E24"):
    """Closest series value on a ratio scale."""
    return min(_around(value, series), key=lambda v: abs(math.log(v / value)))


def _at_least(value, series):
    return min(v for v in _around(value, series) if v >= value * (1 - 1e-9))


def eseries(value, series="E24"):
    x = parse_value(value) if isinstance(value, str) else float(value)
    candidates = _around(x, series)
    return {
        "value": x,
        "series": series.upper(),
        "nearest": nearest(x, series),
        "below": max(v for v in candidates if v < x * (1 - 1e-9)),
        "above": min(v for v in candidates if v > x * (1 + 1e-9)),
        "basis": "basis: IEC 60063 preferred numbers (E96 computed, 3 digits)",
    }


def _fmt_eseries(r):
    err = (r["nearest"] / r["value"] - 1) * 100
    return [f"{r['series']} nearest: {_eng(r['nearest'])} ({err:+.2f} %)",
            f"next below {_eng(r['below'])}, next above {_eng(r['above'])}"]


# --- Current --------------------------------------------------------------------------


def _ipc2152_fit(rise):
    return 117.555 * rise ** -0.913 + 1.15, 0.84 * rise ** -0.108 + 1.159


def _area_mil2(current, rise, external, model):
    if model == "2152":
        a, e = _ipc2152_fit(rise)
        return a * current ** e
    k = 0.048 if external else 0.024
    return (current / (k * rise ** 0.44)) ** (1 / 0.725)


def _current_for_area(area_mil2, rise, external, model):
    if model == "2152":
        a, e = _ipc2152_fit(rise)
        return (area_mil2 / a) ** (1 / e)
    k = 0.048 if external else 0.024
    return k * rise ** 0.44 * area_mil2 ** 0.725


def _resistivity(temp_c):
    return RHO_CU * (1 + ALPHA_CU * (temp_c - 20))


def track(current=None, width=None, rise=10.0, copper_um=35.0, layer="outer",
          length=None, model="2221"):
    if current is None and width is None:
        raise ValueError("give --current or --width")
    _positive(rise=rise, copper_um=copper_um)
    external = layer == "outer"
    thickness_mil = copper_um / 1000 / MIL_MM
    r = {"rise_c": rise, "copper_um": copper_um, "layer": layer, "model": model}
    if width is None:
        _positive(current=current)
        width = _area_mil2(current, rise, external, model) / thickness_mil * MIL_MM
        # The router rounds up to 10 um (whole nanometres first).
        r["router_width_mm"] = math.ceil(math.ceil(width * 1e6) / 10_000) / 100
    else:
        _positive(width=width)
        area = width / MIL_MM * thickness_mil
        capacity = _current_for_area(area, rise, external, model)
        if current is None:
            current = capacity
        else:
            _positive(current=current)
        r["capacity_a"] = capacity
    r["width_mm"] = width
    r["current_a"] = current
    r["area_mm2"] = width * copper_um / 1000
    if length is not None:
        _positive(length=length)
        ohm = _resistivity(25 + rise) * (length / 1000) / (r["area_mm2"] * 1e-6)
        r.update(length_mm=length, resistance_ohm=ohm, drop_v=current * ohm,
                 loss_w=current * current * ohm)
    r["basis"] = (
        "basis: IPC-2152 chart fit (unverified, +-15 %), planes not credited"
        if model == "2152" else
        "basis: IPC-2221 I=k*dT^0.44*A^0.725 (k 0.048 outer/0.024 inner); DC, still air")
    return r


def _fmt_track(r):
    if "router_width_mm" in r:
        head = (f"width {r['width_mm']:.3f} mm (router uses {r['router_width_mm']:.2f}) "
                f"for {r['current_a']:g} A")
    else:
        head = f"{r['width_mm']:g} mm carries {r['capacity_a']:.3g} A"
    lines = [head, f"{r['layer']} {r['copper_um']:g} um, {r['rise_c']:g} degC rise, "
                   f"area {r['area_mm2']:.4g} mm2"]
    if "resistance_ohm" in r:
        lines.append(f"{r['length_mm']:g} mm at {r['current_a']:.3g} A: "
                     f"R {r['resistance_ohm'] * 1000:.3g} mohm, drop "
                     f"{r['drop_v'] * 1000:.3g} mV, loss {r['loss_w']:.3g} W "
                     f"(Cu at {25 + r['rise_c']:g} degC)")
    return lines


def _barrel(drill, plating_um, thickness):
    _positive(drill=drill, plating_um=plating_um, thickness=thickness)
    t = plating_um / 1000
    area_mm2 = PI * (drill + t) * t
    return area_mm2, thickness / 1000 / (K_CU * area_mm2 * 1e-6)


def via(current=None, drill=0.3, plating_um=20.0, rise=10.0, thickness=1.6):
    _positive(rise=rise)
    area_mm2, k_per_w = _barrel(drill, plating_um, thickness)
    amps = _current_for_area(area_mm2 / MIL_MM ** 2, rise, False, "2221")
    r = {"amps_per_via": amps, "rise_c": rise, "drill_mm": drill,
         "plating_um": plating_um, "thickness_mm": thickness, "area_mm2": area_mm2,
         "resistance_ohm": _resistivity(25 + rise) * thickness / 1000 / (area_mm2 * 1e-6),
         "inductance_nh": 0.2 * thickness * (math.log(4 * thickness / drill) + 1),
         "thermal_k_per_w": k_per_w,
         "basis": "basis: IPC-2221 inner-layer law on barrel area pi*(d+t)*t; "
                  "L=0.2h(ln(4h/d)+1); barrel conduction only"}
    if current is not None:
        _positive(current=current)
        r["current_a"] = current
        r["vias_needed"] = math.ceil(current / amps)
    return r


def _fmt_via(r):
    head = f"{r['amps_per_via']:.3g} A per via at {r['rise_c']:g} degC rise"
    if "vias_needed" in r:
        head = f"{r['vias_needed']} via(s) for {r['current_a']:g} A; " + head
    return [head,
            f"drill {r['drill_mm']:g} mm, plating {r['plating_um']:g} um, length "
            f"{r['thickness_mm']:g} mm, copper {r['area_mm2']:.4f} mm2",
            f"R {r['resistance_ohm'] * 1000:.3g} mohm, L {r['inductance_nh']:.3g} nH, "
            f"thermal {r['thermal_k_per_w']:.3g} K/W each"]


def thermal_vias(n, drill=0.3, plating_um=25.0, thickness=1.6):
    _positive(n=n)
    _, one = _barrel(drill, plating_um, thickness)
    return {"k_per_w": one / n, "k_per_w_each": one, "n": n, "drill_mm": drill,
            "plating_um": plating_um, "thickness_mm": thickness,
            "basis": "basis: parallel copper barrels (390 W/mK); no fill, spreading or "
                     "solder resistance"}


def _fmt_thermal_vias(r):
    return [f"{r['k_per_w']:.3g} K/W for {r['n']} vias",
            f"one via {r['k_per_w_each']:.3g} K/W (drill {r['drill_mm']:g} mm, plating "
            f"{r['plating_um']:g} um, length {r['thickness_mm']:g} mm)"]


# --- Transmission lines ---------------------------------------------------------------


def _coth(x):
    return 1 / math.tanh(x)


def _agm(a, b):
    for _ in range(40):
        a, b = (a + b) / 2, math.sqrt(a * b)
    return a


def _k_ratio(k, kp):
    """K(k')/K(k) for modulus k and complement kp."""
    return _agm(1.0, kp) / _agm(1.0, k)


def _z01(u):
    fu = 6 + (2 * PI - 6) * math.exp(-((30.666 / u) ** 0.7528))
    return ETA0 / (2 * PI) * math.log(fu / u + math.sqrt(1 + (2 / u) ** 2))


def _eps_eff_u(u, er):
    u4 = u ** 4
    a = (1 + math.log((u4 + (u / 52) ** 2) / (u4 + 0.432)) / 49
         + math.log(1 + (u / 18.1) ** 3) / 18.7)
    b = 0.564 * ((er - 0.9) / (er + 3)) ** 0.053
    return (er + 1) / 2 + (er - 1) / 2 * (1 + 10 / u) ** (-a * b)


def _width_shift(u, th, er):
    """Hammerstad-Bekkadal thickness shifts of u = w/h: (air, dielectric)."""
    c = _coth(math.sqrt(6.517 * u))
    d1 = th / PI * math.log(1 + 4 * math.e / (th * c * c))
    sech = 1 / math.cosh(math.sqrt(er - 1))
    return d1, 0.5 * (1 + sech) * d1


def _microstrip(w, h, t, er):
    """Hammerstad-Jensen: (Z0, er_eff)."""
    u = w / h
    d1, dr = _width_shift(u, t / h, er) if t > 0 else (0.0, 0.0)
    u1, ur = u + d1, u + dr
    eur = _eps_eff_u(ur, er)
    return _z01(ur) / math.sqrt(eur), eur * (_z01(u1) / _z01(ur)) ** 2


def _coupled_microstrip(w, s, h, t, er):
    """Kirschning-Jansen static modes: (Z0e, Z0o, er_eff_e, er_eff_o)."""
    u, g = w / h, s / h
    if t > 0:
        _, dr = _width_shift(u, t / h, er)
        u += dr
        g = max(g - dr, 0.01)
    eu = _eps_eff_u(u, er)
    zl = _z01(u) / math.sqrt(eu)

    g2 = g * g
    v = u * (20 + g2) / (10 + g2) + g * math.exp(-g)
    v4 = v ** 4
    ae = (1 + math.log((v4 + (v / 52) ** 2) / (v4 + 0.432)) / 49
          + math.log(1 + (v / 18.1) ** 3) / 18.7)
    be = 0.564 * ((er - 0.9) / (er + 3)) ** 0.053
    ee = (er + 1) / 2 + (er - 1) / 2 * (1 + 10 / v) ** (-ae * be)

    ao = 0.7287 * (eu - (er + 1) / 2) * (1 - math.exp(-0.179 * u))
    bo = 0.747 * er / (0.15 + er)
    co = bo - (bo - 0.207) * math.exp(-0.414 * u)
    do = 0.593 + 0.694 * math.exp(-0.562 * u)
    eo = ((er + 1) / 2 + ao - eu) * math.exp(-co * g ** do) + eu

    q1 = 0.8695 * u ** 0.194
    q2 = 1 + 0.7519 * g + 0.189 * g ** 2.31
    q3 = (0.1975 + (16.6 + (8.4 / g) ** 6) ** -0.387
          + math.log(g ** 10 / (1 + (g / 3.4) ** 10)) / 241)
    q4 = 2 * q1 / q2 / (math.exp(-g) * u ** q3 + (2 - math.exp(-g)) * u ** -q3)
    q5 = 1.794 + 1.14 * math.log(1 + 0.638 / (g + 0.517 * g ** 2.43))
    q6 = (0.2305 + math.log(g ** 10 / (1 + (g / 5.8) ** 10)) / 281.3
          + math.log(1 + 0.598 * g ** 1.154) / 5.1)
    q7 = (10 + 190 * g2) / (1 + 82.3 * g2 * g)
    q8 = math.exp(-6.5 - 0.95 * math.log(g) - (g / 0.15) ** 5)
    q9 = math.log(q7) * (q8 + 1 / 16.5)
    q10 = (q2 * q4 - q5 * math.exp(math.log(u) * q6 * u ** -q9)) / q2

    z0e = zl * math.sqrt(eu / ee) / (1 - zl * math.sqrt(eu) * q4 / ETA0)
    z0o = zl * math.sqrt(eu / eo) / (1 - zl * math.sqrt(eu) * q10 / ETA0)
    return z0e, z0o, ee, eo


def _cpw(w, gap, h, t, er):
    """Wadell coplanar waveguide: (Z0, er_eff); h None = no lower plane."""
    if t > 0:
        d = 1.25 * t / PI * (1 + math.log(4 * PI * w / t))
        w, gap = w + d, gap - d
        if gap <= 0:
            raise ValueError("gap is smaller than the copper-thickness edge shift")
    a, b = w / 2, w / 2 + gap
    kr = 1 / _k_ratio(a / b, math.sqrt(1 - (a / b) ** 2))  # K(k)/K(k')
    if h is None:
        ee = (er + 1) / 2
        return 30 * PI / math.sqrt(ee) / kr, ee
    k3 = math.tanh(PI * a / (2 * h)) / math.tanh(PI * b / (2 * h))
    k3r = 1 / _k_ratio(k3, math.sqrt(1 - k3 * k3))
    q = k3r / kr
    ee = (1 + er * q) / (1 + q)
    return 60 * PI / math.sqrt(ee) / (kr + k3r), ee


def _stripline(w, b, t, er):
    """Centred stripline: Cohn/Wadell wide strip, round-wire equivalent if narrow."""
    if 4 * t >= b:
        raise ValueError("copper must be thinner than b/4")
    if w / (b - t) < 0.35:
        if w < t:
            raise ValueError("strip narrower than its thickness is outside the model")
        if t == 0:
            d0 = w / 2
        else:
            ratio = t / w
            d0 = w / 2 * (1 + ratio / PI
                          * (1 + math.log(4 * PI * w / t) + 0.551 * ratio * ratio))
        arg = 4 * b / (PI * d0)
        if arg <= 1:
            raise ValueError("outside the narrow-strip model")
        return 60 / math.sqrt(er) * math.log(arg)
    x = 1 / (1 - t / b)
    second = 0.0 if t == 0 else (x - 1) * math.log(x * x - 1)
    cf = (2 * x * math.log(x + 1) - second) / PI
    return ETA0 / (4 * math.sqrt(er)) / (w / (b - t) + cf)


def _coupled_stripline(w, s, b, er):
    """Cohn's exact zero-thickness edge-coupled stripline: (Z0e, Z0o)."""
    a, c = PI * w / (2 * b), PI * (w + s) / (2 * b)
    pref = 30 * PI / math.sqrt(er)
    out = []
    for k in (math.tanh(a) * math.tanh(c), math.tanh(a) * _coth(c)):
        out.append(pref * _k_ratio(k, math.sqrt(max(1 - k * k, 0.0))))
    return out[0], out[1]


_BASIS = {
    "microstrip": "basis: Hammerstad-Jensen 1980 + Bekkadal thickness; no solder mask "
                  "(lowers Z 1-3 ohm)",
    "stripline": "basis: Cohn/Wadell, centred strip, t<b/4; offset striplines differ",
    "cpwg": "basis: Wadell/Ghione-Naldi conformal mapping + Gupta thickness; no mask",
    "diff-microstrip": "basis: Kirschning-Jansen 1984 static (er 1-20, 0.1<=w/h,s/h<=10); "
                       "up to ~3 % high with 35 um copper; no mask",
    "diff-stripline": "basis: Cohn 1955 exact, centred, ZERO thickness; real copper reads "
                      "a few % lower",
}


def _line(kind, width, h, b, t_mm, er, gap):
    if kind == "microstrip":
        z, ee = _microstrip(width, h, t_mm, er)
        return {"z_ohm": z, "er_eff": ee}
    if kind == "stripline":
        return {"z_ohm": _stripline(width, b, t_mm, er), "er_eff": er}
    if kind == "cpwg":
        z, ee = _cpw(width, gap, h, t_mm, er)
        return {"z_ohm": z, "er_eff": ee}
    if kind == "diff-microstrip":
        ze, zo, _, eo = _coupled_microstrip(width, gap, h, t_mm, er)
        return {"z_ohm": 2 * zo, "z_odd_ohm": zo, "z_even_ohm": ze, "er_eff": eo}
    ze, zo = _coupled_stripline(width, gap, b, er)
    return {"z_ohm": 2 * zo, "z_odd_ohm": zo, "z_even_ohm": ze, "er_eff": er}


def impedance(type, width=None, target=None, h=None, b=None, t=35.0, er=4.3, gap=None):
    if type not in _BASIS:
        raise ValueError(f"unknown line type {type!r}")
    if (width is None) == (target is None):
        raise ValueError("give exactly one of --width and --target")
    _not_negative(t=t)
    if not (math.isfinite(er) and 1 <= er <= 20):
        raise ValueError("er must be within 1..20")
    stripline = type.endswith("stripline")
    if stripline:
        _positive(b=b)
    elif type != "cpwg" or h is not None:
        _positive(h=h)
    if type.startswith("diff") or type == "cpwg":
        _positive(gap=gap)
    t_mm = t / 1000

    def at(w):
        return _line(type, w, h, b, t_mm, er, gap)

    if width is None:
        _positive(target=target)
        lo = max(t_mm, 0.001) if type == "stripline" else 0.001
        hi = 100 * (b if stripline else (gap if type == "cpwg" else h))
        if not at(hi)["z_ohm"] <= target < at(lo)["z_ohm"]:
            raise ValueError(f"{target:g} ohm is not reachable with this geometry")
        for _ in range(60):
            mid = (lo + hi) / 2
            if at(mid)["z_ohm"] <= target:
                hi = mid
            else:
                lo = mid
        width = hi
    else:
        _positive(width=width)
    r = {"type": type, "width_mm": width, "er": er, "t_um": t, **at(width)}
    for name, v in (("h_mm", h), ("b_mm", b), ("gap_mm", gap), ("target_ohm", target)):
        if v is not None:
            r[name] = v
    r["delay_ps_mm"] = math.sqrt(r["er_eff"]) / C_MM_PS
    r["basis"] = _BASIS[type]
    return r


def _fmt_impedance(r):
    diff = "Zdiff" if r["type"].startswith("diff") else "Z0"
    if "target_ohm" in r:
        head = f"width {r['width_mm']:.3f} mm for {diff} {r['target_ohm']:g} ohm"
    else:
        head = f"{diff} {r['z_ohm']:.1f} ohm at width {r['width_mm']:g} mm"
    geometry = ", ".join(f"{k} {r[k + '_mm']:g} mm" for k in ("h", "b", "gap")
                         if k + "_mm" in r)
    lines = [head, f"{r['type']}: {geometry}, t {r['t_um']:g} um, er {r['er']:g}"]
    if "z_odd_ohm" in r:
        lines.append(f"Zodd {r['z_odd_ohm']:.1f}, Zeven {r['z_even_ohm']:.1f} ohm")
    lines.append(f"er_eff {r['er_eff']:.2f}, delay {r['delay_ps_mm']:.2f} ps/mm")
    return lines


def _delay(er_eff):
    if not (math.isfinite(er_eff) and er_eff >= 1):
        raise ValueError("er-eff must be at least 1")
    return math.sqrt(er_eff) / C_MM_PS


def critical(rise, er_eff=3.2):
    _positive(rise=rise)
    delay = _delay(er_eff)
    return {"length_mm": rise * 1000 / 6 / delay, "rise_ns": rise, "er_eff": er_eff,
            "delay_ps_mm": delay, "bandwidth_mhz": 350 / rise, "knee_mhz": 500 / rise,
            "basis": "basis: one-way delay >= rise/6 (rule of thumb); 0.35/tr for "
                     "10-90 % edges, 0.5/tr Johnson knee"}


def _fmt_critical(r):
    return [f"treat as transmission line above {r['length_mm']:.1f} mm",
            f"rise {r['rise_ns']:g} ns, er_eff {r['er_eff']:g}, {r['delay_ps_mm']:.2f} ps/mm",
            f"bandwidth 0.35/tr = {_eng(r['bandwidth_mhz'] * 1e6, 'Hz')}, "
            f"knee 0.5/tr = {_eng(r['knee_mhz'] * 1e6, 'Hz')}"]


def wavelength(f, er_eff=3.2):
    _positive(f=f)
    _delay(er_eff)
    lam = C_MM_PS * 1e6 / (f * math.sqrt(er_eff))
    return {"lambda_mm": lam, "quarter_mm": lam / 4, "stitch_mm": lam / 20,
            "stitch_max_mm": lam / 10, "f_mhz": f, "er_eff": er_eff,
            "basis": "basis: c/(f*sqrt(er_eff)); via stitching lambda/20, never above "
                     "lambda/10 (use the highest harmonic of concern)"}


def _fmt_wavelength(r):
    return [f"lambda {r['lambda_mm']:.4g} mm at {r['f_mhz']:g} MHz (er_eff {r['er_eff']:g})",
            f"lambda/4 {r['quarter_mm']:.4g} mm",
            f"via stitching pitch {r['stitch_mm']:.3g} mm (upper limit "
            f"{r['stitch_max_mm']:.3g} mm)"]


def skew(ps=None, mm=None, er_eff=3.2):
    if (ps is None) == (mm is None):
        raise ValueError("give exactly one of --ps and --mm")
    delay = _delay(er_eff)
    if ps is None:
        _not_negative(mm=mm)
        ps = mm * delay
    else:
        _not_negative(ps=ps)
        mm = ps / delay
    return {"ps": ps, "mm": mm, "er_eff": er_eff, "delay_ps_mm": delay,
            "basis": "basis: TEM delay sqrt(er_eff)/c; vias, package and weave skew not "
                     "included"}


def _fmt_skew(r):
    return [f"{r['ps']:.4g} ps = {r['mm']:.4g} mm",
            f"er_eff {r['er_eff']:g}, {r['delay_ps_mm']:.3f} ps/mm"]


# --- Crystal --------------------------------------------------------------------------


def crystal(cl, esr, f, c0=3.0, stray=4.0, gm=None, gm_crit_max=None, cm=None, vpp=None,
            series="E24"):
    _positive(cl=cl, esr=esr, f=f)
    _not_negative(c0=c0, stray=stray)
    ideal = 2 * (cl - stray)
    if ideal <= 0:
        raise ValueError("stray capacitance is not below CL: no load capacitors fit")
    c = nearest(ideal, series)
    actual = c / 2 + stray
    f_hz = f * 1e6
    gm_crit = 4 * esr * (2 * PI * f_hz) ** 2 * ((c0 + cl) * 1e-12) ** 2 * 1e3
    r = {"c_pf": c, "c_ideal_pf": ideal, "cl_actual_pf": actual, "cl_pf": cl,
         "stray_pf": stray, "gm_crit_ma_v": gm_crit,
         "r_ext_ohm": 1 / (2 * PI * f_hz * c * 1e-12)}
    if cm is not None:
        _positive(cm=cm)
        cm_pf = cm / 1000
        r["freq_error_ppm"] = (cm_pf / (2 * (c0 + actual)) - cm_pf / (2 * (c0 + cl))) * 1e6
    if gm_crit_max is not None:
        _positive(gm_crit_max=gm_crit_max)
        r["gm_crit_max_ma_v"] = gm_crit_max
        r["gm_ok"] = gm_crit <= gm_crit_max
    elif gm is not None:
        _positive(gm=gm)
        r["gm_margin"] = gm / gm_crit
        r["gm_ok"] = r["gm_margin"] >= 5
    if vpp is not None:
        _positive(vpp=vpp)
        c_tot = (c + stray / 2) * 1e-12
        r["drive_uw"] = esr * (PI * f_hz * c_tot * vpp) ** 2 / 2 * 1e6
    r["basis"] = ("basis: CL=C/2+Cstray; ST AN2867 gm_crit=4*ESR*(2piF)^2*(C0+CL)^2, "
                  "DL=ESR*(pi*F*Ctot*Vpp)^2/2, Ctot=C1+Cstray/2; verify on the board")
    return r


def _fmt_crystal(r):
    lines = [f"C1 = C2 = {r['c_pf']:g} pF (ideal {r['c_ideal_pf']:.3g} pF)",
             f"resulting CL {r['cl_actual_pf']:.3g} pF (spec {r['cl_pf']:g}, stray "
             f"{r['stray_pf']:g})" + (f", error {r['freq_error_ppm']:+.1f} ppm"
                                       if "freq_error_ppm" in r else "")]
    text = f"gm_crit {r['gm_crit_ma_v']:.3g} mA/V"
    if "gm_ok" in r:
        verdict = "OK" if r["gm_ok"] else "FAIL"
        if "gm_margin" in r:
            text += f", margin {r['gm_margin']:.1f} (>=5): {verdict}"
        else:
            text += f" <= max {r['gm_crit_max_ma_v']:g}: {verdict}"
    else:
        text += " (give --gm or --gm-crit-max for a verdict)"
    lines.append(text)
    text = f"R_ext start {_eng(r['r_ext_ohm'], 'ohm')}"
    if "drive_uw" in r:
        text += f", drive level {r['drive_uw']:.3g} uW (compare with crystal max)"
    lines.append(text)
    return lines


# --- Dividers and regulators ----------------------------------------------------------


def divider(vout, vref=None, vin=None, series="E96", total=None, bottom=None, tol=1.0,
            vref_tol=0.0):
    """vref: feedback divider Vout = Vref*(1+Rt/Rb); vin: Vout = Vin*Rb/(Rt+Rb)."""
    if (vref is None) == (vin is None):
        raise ValueError("give exactly one of --vref and --vin")
    source = vref if vin is None else vin
    _positive(vout=vout, source=source)
    _not_negative(tol=tol, vref_tol=vref_tol)
    if tol >= 100 or vref_tol >= 100:
        raise ValueError("tolerance must be below 100 %")
    if vin is None and vout <= vref or vref is None and vout >= vin:
        raise ValueError("vout must be above vref, or below vin")
    ratio = vout / vref - 1 if vin is None else vin / vout - 1  # Rt / Rb
    if bottom is not None:
        low, high = bottom
        _positive(bottom_low=low, bottom_high=high)
        if high < low or high / low > 1e6:
            raise ValueError("bad bottom range")
    else:
        total = 100e3 if total is None else total
        _positive(total=total)
        low, high = total / (1 + ratio) / 2, total / (1 + ratio) * 2
    decades = range(math.floor(math.log10(low)), math.floor(math.log10(high)) + 1)
    bottoms = [v for d in decades for m in series_values(series)
               if low * 0.999999 <= (v := float(f"{m * 10.0 ** d:.12g}")) <= high * 1.000001]
    if not bottoms:
        raise ValueError("no series value in the bottom range")

    def output(src, rt, rb):
        return src * (1 + rt / rb) if vin is None else src * rb / (rt + rb)

    def rank(pair):
        rt, rb = pair
        away = 0.0 if total is None else abs(math.log((rt + rb) / total))
        return (round(abs(output(source, rt, rb) / vout - 1), 6), away, rb)

    best = sorted(((nearest(rb * ratio, series), rb) for rb in bottoms), key=rank)[:3]
    e, ev = tol / 100, vref_tol / 100 if vin is None else 0.0
    pairs = []
    for rt, rb in best:
        corners = [output(source * (1 + s), rt * (1 + i), rb * (1 + j))
                   for s in (-ev, ev) for i in (-e, e) for j in (-e, e)]
        nominal = output(source, rt, rb)
        pairs.append({"r_top": rt, "r_bottom": rb, "vout_v": nominal,
                      "error_pct": (nominal / vout - 1) * 100,
                      "vout_min_v": min(corners), "vout_max_v": max(corners),
                      "current_a": (nominal if vin is None else source) / (rt + rb)})
    return {"pairs": pairs, "vout_v": vout, "series": series, "tol_pct": tol,
            "vref_tol_pct": vref_tol,
            "basis": ("basis: Vout=Vref(1+Rt/Rb), FB bias current ignored; corner worst case"
                      if vin is None else
                      "basis: Vout=Vin*Rb/(Rt+Rb), unloaded; corner worst case")}


def _fmt_divider(r):
    lines = [f"R_top {_eng(p['r_top'])} / R_bottom {_eng(p['r_bottom'])}: "
             f"{p['vout_v']:.4g} V ({p['error_pct']:+.2f} %), worst "
             f"{p['vout_min_v']:.4g}..{p['vout_max_v']:.4g} V, {_eng(p['current_a'], 'A')}"
             for p in r["pairs"]]
    lines.append(f"target {r['vout_v']:g} V, {r['series']}, resistors {r['tol_pct']:g} %, "
                 f"vref {r['vref_tol_pct']:g} %")
    return lines


def _converter_inputs(vin_min, vin_max, vout, iout, fsw, ripple, vripple, dvin):
    _positive(vin_min=vin_min, vin_max=vin_max, vout=vout, iout=iout, fsw=fsw,
              ripple=ripple, vripple=vripple, dvin=dvin)
    if vin_max < vin_min:
        raise ValueError("vin-max is below vin-min")


def buck(vin_min, vin_max, vout, iout, fsw, ripple=0.3, vripple=20.0, istep=None,
         vdroop=None, dvin=100.0):
    _converter_inputs(vin_min, vin_max, vout, iout, fsw, ripple, vripple, dvin)
    if vout >= vin_min:
        raise ValueError("a buck needs vout below vin-min")
    f = fsw * 1e3
    d_min, d_max = vout / vin_max, vout / vin_min
    ideal = (vin_max - vout) * d_min / (f * ripple * iout)
    inductor = _at_least(ideal, "E6")
    di = (vin_max - vout) * d_min / (f * inductor)
    d = min(max(0.5, d_min), d_max)  # worst case for the input capacitor
    r = {"l_uh": inductor * 1e6, "l_ideal_uh": ideal * 1e6, "duty_min": d_min,
         "duty_max": d_max, "ripple_a": di, "i_peak_a": iout + di / 2,
         "i_rms_a": math.sqrt(iout ** 2 + di ** 2 / 12),
         "cin_rms_a": iout * math.sqrt(d * (1 - d)),
         "cin_uf": iout * d * (1 - d) / (f * dvin / 1000) * 1e6,
         "cout_ripple_uf": di / (8 * f * vripple / 1000) * 1e6,
         "vripple_mv": vripple, "dvin_mv": dvin}
    if istep is not None:
        droop = vout * 30.0 if vdroop is None else vdroop  # default 3 % of vout, in mV
        _positive(istep=istep, vdroop=droop)
        r["cout_step_uf"] = istep ** 2 * inductor / (2 * vout * droop / 1000) * 1e6
        r.update(istep_a=istep, vdroop_mv=droop)
    r["basis"] = ("basis: ideal CCM buck (no losses), ESR ripple ignored; MLCCs lose "
                  "capacitance with DC bias, derate (often 50 % or more); Isat > I_peak")
    return r


def boost(vin_min, vin_max, vout, iout, fsw, ripple=0.3, vripple=20.0, istep=None,
          vdroop=None, dvin=100.0):
    _converter_inputs(vin_min, vin_max, vout, iout, fsw, ripple, vripple, dvin)
    if vout <= vin_max:
        raise ValueError("a boost needs vout above vin-max")
    f = fsw * 1e3
    d = 1 - vin_min / vout
    i_in = iout / (1 - d)
    ideal = vin_min * d / (f * ripple * i_in)
    inductor = _at_least(ideal, "E6")
    di = vin_min * d / (f * inductor)
    d_low = 1 - vin_max / vout
    worst = min(max(0.5, d_low), d)  # ripple vin*D peaks at D = 0.5
    di_max = vout * (1 - worst) * worst / (f * inductor)
    r = {"l_uh": inductor * 1e6, "l_ideal_uh": ideal * 1e6, "duty_min": d_low,
         "duty_max": d, "ripple_a": di, "i_in_a": i_in, "i_peak_a": i_in + di / 2,
         "i_rms_a": math.sqrt(i_in ** 2 + di ** 2 / 12),
         "cin_rms_a": di_max / math.sqrt(12),
         "cin_uf": di_max / (8 * f * dvin / 1000) * 1e6,
         "cout_rms_a": iout * math.sqrt(d / (1 - d)),
         "cout_ripple_uf": iout * d / (f * vripple / 1000) * 1e6,
         "vripple_mv": vripple, "dvin_mv": dvin}
    if istep is not None:
        droop = vout * 30.0 if vdroop is None else vdroop
        _positive(istep=istep, vdroop=droop)
        rhpz = vout / iout * (1 - d) ** 2 / (2 * PI * inductor)
        crossover = min(rhpz / 5, f / 10)
        r["cout_step_uf"] = istep / (2 * PI * crossover * droop / 1000) * 1e6
        r.update(istep_a=istep, vdroop_mv=droop)
    r["basis"] = ("basis: ideal CCM boost (no losses: add ~10-15 % to currents); step Cout "
                  "from RHP-zero/5 crossover (rough); derate MLCCs for DC bias")
    return r


def _fmt_converter(r):
    lines = [f"L {r['l_uh']:g} uH (min {r['l_ideal_uh']:.3g}), I_peak "
             f"{r['i_peak_a']:.3g} A, I_rms {r['i_rms_a']:.3g} A",
             f"duty {r['duty_min']:.3f}..{r['duty_max']:.3f}, ripple current "
             f"{r['ripple_a']:.3g} A",
             f"Cin >= {r['cin_uf']:.3g} uF ({r['dvin_mv']:g} mV), RMS {r['cin_rms_a']:.3g} A"]
    text = f"Cout >= {r['cout_ripple_uf']:.3g} uF ({r['vripple_mv']:g} mV ripple)"
    if "cout_rms_a" in r:
        text += f", RMS {r['cout_rms_a']:.3g} A"
    lines.append(text)
    if "cout_step_uf" in r:
        lines.append(f"load step {r['istep_a']:g} A: Cout >= {r['cout_step_uf']:.3g} uF "
                     f"for {r['vdroop_mv']:g} mV (approx.)")
    return lines


def ldo(vin, vout, iout, theta_ja, iq=0.0, ta=40.0, tj_max=125.0):
    _positive(vin=vin, vout=vout, iout=iout, theta_ja=theta_ja)
    _not_negative(iq=iq)
    if vin <= vout:
        raise ValueError("vin must be above vout")
    if not (math.isfinite(ta) and math.isfinite(tj_max) and tj_max > ta):
        raise ValueError("tj-max must be above ta")
    iq_a = iq * 1e-6
    loss = (vin - vout) * iout + vin * iq_a
    tj = ta + loss * theta_ja
    return {"loss_w": loss, "tj_c": tj, "margin_c": tj_max - tj,
            "efficiency_pct": vout * iout / (vin * (iout + iq_a)) * 100,
            "iout_max_a": max(((tj_max - ta) / theta_ja - vin * iq_a) / (vin - vout), 0.0),
            "theta_ja": theta_ja, "ta_c": ta, "tj_max_c": tj_max,
            "basis": "basis: P=(Vin-Vout)Iout+Vin*Iq, Tj=Ta+P*theta_JA (theta_JA depends on "
                     "copper area); check dropout separately"}


def _fmt_ldo(r):
    verdict = "OK" if r["margin_c"] >= 0 else "OVER TEMPERATURE"
    return [f"Tj {r['tj_c']:.0f} degC, margin {r['margin_c']:.0f} K: {verdict}",
            f"loss {r['loss_w']:.3g} W, efficiency {r['efficiency_pct']:.1f} %",
            f"max Iout {r['iout_max_a']:.3g} A at Tj {r['tj_max_c']:g}, Ta {r['ta_c']:g} "
            f"degC, theta_JA {r['theta_ja']:g} K/W"]


# --- Small circuits -------------------------------------------------------------------


def rc(r=None, c=None, f=None):
    if sum(v is not None for v in (r, c, f)) != 2:
        raise ValueError("give exactly two of --r, --c, --f")
    _positive(**{k: v for k, v in (("r", r), ("c", c), ("f", f)) if v is not None})
    solved = "f" if f is None else "r" if r is None else "c"
    if f is None:
        f = 1 / (2 * PI * r * c)
    elif r is None:
        r = 1 / (2 * PI * f * c)
    else:
        c = 1 / (2 * PI * f * r)
    return {"r_ohm": r, "c_f": c, "f_hz": f, "tau_s": r * c, "solved": solved,
            "basis": "basis: first-order RC, f(-3 dB)=1/(2piRC); source and load ignored"}


def _fmt_rc(r):
    values = {"r": f"R {_eng(r['r_ohm'], 'ohm')}", "c": f"C {_eng(r['c_f'], 'F')}",
              "f": f"f {_eng(r['f_hz'], 'Hz')}"}
    head = values.pop(r["solved"])
    return [head, "with " + ", ".join(values.values()),
            f"tau {_eng(r['tau_s'], 's')}, 10-90 % rise {_eng(2.197 * r['tau_s'], 's')}"]


def led(v, vf, i):
    _positive(v=v, vf=vf, i=i)
    if v <= vf:
        raise ValueError("supply must be above the forward voltage")
    ideal = (v - vf) / (i / 1000)
    ohm = _at_least(ideal, "E24")
    amps = (v - vf) / ohm
    power = amps * amps * ohm
    package = next((name for name, rating in (("0603", 0.1), ("0805", 0.125),
                                              ("1206", 0.25)) if power <= rating / 2), None)
    return {"r_ohm": ohm, "r_ideal_ohm": ideal, "i_ma": amps * 1000, "power_w": power,
            "package": package or "above 1206",
            "basis": "basis: R=(V-Vf)/I rounded up to E24; 0603 0.1 W, 0805 0.125 W, "
                     "1206 0.25 W, used to 50 %"}


def _fmt_led(r):
    return [f"R {_eng(r['r_ohm'], 'ohm')}, package {r['package']}",
            f"ideal {r['r_ideal_ohm']:.4g} ohm, actual {r['i_ma']:.3g} mA",
            f"resistor power {r['power_w'] * 1000:.3g} mW"]


def i2c(vdd, cbus, speed=400):
    _positive(vdd=vdd, cbus=cbus)
    modes = {100: (1000e-9, 3e-3), 400: (300e-9, 3e-3), 1000: (120e-9, 20e-3)}
    if speed not in modes:
        raise ValueError("speed must be 100, 400 or 1000 kHz")
    if vdd <= 0.4:
        raise ValueError("vdd must be above 0.4 V")
    tr, iol = modes[speed]
    low, high = (vdd - 0.4) / iol, tr / (0.8473 * cbus * 1e-12)
    inside = [v for v in _around(math.sqrt(low * high), "E24") if low <= v <= high]
    ohm = (min(inside, key=lambda v: abs(math.log(v / math.sqrt(low * high))))
           if inside else None)
    return {"r_ohm": ohm, "r_min_ohm": low, "r_max_ohm": high, "vdd_v": vdd,
            "cbus_pf": cbus, "speed_khz": speed,
            "basis": "basis: NXP UM10204 Rmin=(Vdd-0.4)/Iol, Rmax=tr/(0.8473*Cb); Cb max "
                     "400 pF (550 at 1 MHz)"}


def _fmt_i2c(r):
    head = (f"pull-up {_eng(r['r_ohm'], 'ohm')}" if r["r_ohm"] is not None else
            "no resistor works: lower speed or bus capacitance, or add a buffer")
    return [head, f"Rmin {r['r_min_ohm']:.0f} ohm, Rmax {r['r_max_ohm']:.0f} ohm",
            f"Vdd {r['vdd_v']:g} V, {r['cbus_pf']:g} pF, {r['speed_khz']} kHz"]


def pdn(v=None, istep=None, ripple_pct=5.0, c=None, esl=None, esr_mohm=10.0, n=1, f=None):
    """c in uF, esl in nH, f in MHz."""
    r = {}
    if v is not None or istep is not None:
        _positive(v=v, istep=istep, ripple_pct=ripple_pct)
        r["z_target_ohm"] = v * ripple_pct / 100 / istep
        r.update(v=v, ripple_pct=ripple_pct, istep_a=istep)
    if c is not None or esl is not None or f is not None:
        _positive(c=c, esl=esl, n=n)
        _not_negative(esr_mohm=esr_mohm)
        farad, henry, ohm = c * 1e-6, esl * 1e-9, esr_mohm / 1000
        r.update(srf_mhz=1 / (2 * PI * math.sqrt(henry * farad)) / 1e6, n=n, c_uf=c,
                 esl_nh=esl, esr_mohm=esr_mohm)
        if f is not None:
            _positive(f=f)
            w = 2 * PI * f * 1e6
            r["z_ohm"] = math.hypot(ohm / n, w * henry / n - 1 / (w * farad * n))
            r["f_mhz"] = f
    if not r:
        raise ValueError("give --v and --istep, and/or --c and --esl")
    r["basis"] = ("basis: Ztarget=V*ripple/Istep; capacitor as series RLC, n identical in "
                  "parallel; include mounting inductance in ESL")
    return r


def _fmt_pdn(r):
    lines = []
    if "z_target_ohm" in r:
        lines.append(f"target impedance {_eng(r['z_target_ohm'], 'ohm')} "
                     f"({r['v']:g} V, {r['ripple_pct']:g} %, {r['istep_a']:g} A step)")
    if "srf_mhz" in r:
        lines.append(f"SRF {r['srf_mhz']:.3g} MHz ({r['c_uf']:g} uF, {r['esl_nh']:g} nH)")
        text = (f"{r['n']} in parallel: |Z| {_eng(r['z_ohm'], 'ohm')} at {r['f_mhz']:g} MHz"
                if "z_ohm" in r else f"{r['n']} in parallel (give --f for |Z|)")
        lines.append(text + f", ESR {r['esr_mohm']:g} mohm each")
    if len(lines) == 1:
        lines.append("keep the PDN below this up to the highest current-edge frequency")
    return lines


# Columns B1, B2, B3, B4, A5, A6, A7 (mm) up to the row's voltage.
_SPACING = (
    (15, (.05, .1, .1, .05, .13, .13, .13)),
    (30, (.05, .1, .1, .05, .13, .25, .13)),
    (50, (.1, .6, .6, .13, .13, .4, .13)),
    (100, (.1, .6, 1.5, .13, .13, .5, .13)),
    (150, (.2, .6, 3.2, .4, .4, .8, .4)),
    (170, (.2, 1.25, 3.2, .4, .4, .8, .4)),
    (250, (.2, 1.25, 6.4, .4, .4, .8, .4)),
    (300, (.2, 1.25, 12.5, .4, .4, .8, .8)),
    (500, (.25, 2.5, 12.5, .8, .8, 1.5, .8)),
)
_SPACING_PER_VOLT = (.0025, .005, .025, .00305, .00305, .00305, .00305)


def spacing(v):
    _not_negative(v=v)
    row = next((values for top, values in _SPACING if v <= top), None)
    if row is None:
        row = tuple(a + (v - 500) * s for a, s in zip(_SPACING[-1][1], _SPACING_PER_VOLT))
    r = {"v": v, "b1_mm": row[0], "b2_mm": row[1], "b4_mm": row[3], "a6_mm": row[5]}
    if v > 42.4:
        r["warning"] = ("WARNING: functional spacing only; isolation from mains/hazardous "
                        "voltage needs IEC 62368-1 / 60664-1 creepage and clearance")
    r["basis"] = "basis: IPC-2221B table 6-1 (peak or DC, up to 3050 m for B2/B4)"
    return r


def _fmt_spacing(r):
    lines = [f"{r['v']:g} V: B4 (mask-coated outer) {r['b4_mm']:.3g} mm",
             f"B1 (inner) {r['b1_mm']:.3g}, B2 (outer uncoated) {r['b2_mm']:.3g}, "
             f"A6 (bare leads) {r['a6_mm']:.3g} mm"]
    if "warning" in r:
        lines.append(r["warning"])
    return lines


# --- Command line ---------------------------------------------------------------------


def _number(text):
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError("must be finite")
    return value


# What a plain number means, per option; "18pF", "8M" or "250u" are converted. (unit, size in SI units)
_UNITS = {"cl": ("pF", 1e-12), "c0": ("pF", 1e-12), "stray": ("pF", 1e-12), "cbus": ("pF", 1e-12), "cm": ("fF", 1e-15),
          "gm": ("mA/V", 1e-3), "gm_crit_max": ("mA/V", 1e-3), "c": ("uF", 1e-6), "esl": ("nH", 1e-9), "f": ("MHz", 1e6),
          "fsw": ("kHz", 1e3), "i": ("mA", 1e-3), "istep": ("A", 1), "current": ("A", 1), "iout": ("A", 1),
          "vripple": ("mV", 1e-3), "vdroop": ("mV", 1e-3), "dvin": ("mV", 1e-3), "esr": ("ohm", 1), "esr_mohm": ("mohm", 1e-3)}
_PLAIN = {"width": "mm", "h": "mm", "b": "mm", "gap": "mm", "length": "mm", "drill": "mm", "thickness": "mm", "mm": "mm",
          "t": "um", "copper_um": "um", "plating_um": "um", "rise": "K", "ps": "ps", "v": "V", "vf": "V", "vin": "V", "vout": "V",
          "vref": "V", "vin_min": "V", "vin_max": "V", "vdd": "V", "vpp": "V", "target": "ohm", "ripple": "part of Iout",
          "ripple_pct": "%", "theta_ja": "K/W", "ta": "C", "tj_max": "C", "iq": "A", "tol": "%", "vref_tol": "%"}


def _quantity(topic, name):
    """The parser of an option and its help text."""
    if topic == "critical" and name == "rise":
        unit, size = "ns", 1e-9
    elif name in _UNITS:
        unit, size = _UNITS[name]
    else:
        return _number, _PLAIN.get(name, "")

    def quantity(text):
        if _is_float(text):
            return _number(text)
        try:
            return parse_value(re.sub(r"(?<=[A-Za-z\u00b5\u03bc\d])(A/V|S|s|A|V)$", "", text.strip())) / size
        except ValueError as e:
            raise argparse.ArgumentTypeError(str(e)) from None
    return quantity, unit


def _value(text):
    try:
        return parse_value(text)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e)) from None


def _range(text):
    low, sep, high = text.partition(":")
    if not sep:
        raise argparse.ArgumentTypeError("expected low:high, e.g. 1k:10k")
    return _value(low), _value(high)


def _series(text):
    if text.upper() not in _SERIES:
        raise argparse.ArgumentTypeError("choose E6, E12, E24 or E96")
    return text.upper()


def _parser():
    top = argparse.ArgumentParser(prog="calc", description="PCB design calculators.")
    subs = top.add_subparsers(dest="topic", required=True)

    def command(name, func, fmt, required=(), optional=(), kind=_number):
        p = subs.add_parser(name)
        p.set_defaults(func=func, fmt=fmt)
        p.add_argument("--json", action="store_true")
        # Unset options stay absent, so the functions' defaults apply.
        for names, is_required in ((required, True), (optional, False)):
            for n in names:
                parse, unit = (kind, "e.g. 4k7") if kind is not _number else _quantity(name, n)
                p.add_argument("--" + n.replace("_", "-"), type=parse, required=is_required,
                               help=unit.replace("%", "%%"), default=argparse.SUPPRESS)
        return p

    p = command("track", track, _fmt_track,
                optional=("current", "width", "rise", "copper_um", "length"))
    p.add_argument("--layer", choices=("outer", "inner"), default=argparse.SUPPRESS)
    p.add_argument("--model", choices=("2221", "2152"), default=argparse.SUPPRESS)
    command("via", via, _fmt_via,
            optional=("current", "drill", "plating_um", "rise", "thickness"))
    p = command("impedance", impedance, _fmt_impedance,
                optional=("width", "target", "h", "b", "t", "er", "gap"))
    p.add_argument("--type", choices=tuple(_BASIS), required=True)
    p = command("crystal", crystal, _fmt_crystal, required=("cl", "esr", "f"),
                optional=("c0", "stray", "gm", "gm_crit_max", "cm", "vpp"))
    p.add_argument("--series", type=_series, default=argparse.SUPPRESS)
    p = command("divider", divider, _fmt_divider, required=("vout",),
                optional=("vref", "vin", "tol", "vref_tol"))
    p.add_argument("--series", type=_series, default=argparse.SUPPRESS)
    group = p.add_mutually_exclusive_group()
    group.add_argument("--total", type=_value, default=argparse.SUPPRESS)
    group.add_argument("--bottom", type=_range, default=argparse.SUPPRESS)
    for name, func in (("buck", buck), ("boost", boost)):
        command(name, func, _fmt_converter,
                required=("vin_min", "vin_max", "vout", "iout", "fsw"),
                optional=("ripple", "vripple", "istep", "vdroop", "dvin"))
    command("ldo", ldo, _fmt_ldo, required=("vin", "vout", "iout", "theta_ja"),
            optional=("iq", "ta", "tj_max"))
    command("rc", rc, _fmt_rc, optional=("r", "c", "f"), kind=_value)
    command("led", led, _fmt_led, required=("v", "vf", "i"))
    p = command("i2c", i2c, _fmt_i2c, required=("vdd", "cbus"))
    p.add_argument("--speed", type=int, choices=(100, 400, 1000), default=argparse.SUPPRESS)
    command("critical", critical, _fmt_critical, required=("rise",), optional=("er_eff",))
    command("wavelength", wavelength, _fmt_wavelength, required=("f",),
            optional=("er_eff",))
    command("skew", skew, _fmt_skew, optional=("ps", "mm", "er_eff"))
    p = command("pdn", pdn, _fmt_pdn,
                optional=("v", "istep", "ripple_pct", "c", "esl", "esr_mohm", "f"))
    p.add_argument("--n", type=int, default=argparse.SUPPRESS)
    command("spacing", spacing, _fmt_spacing, required=("v",))
    p = command("eseries", eseries, _fmt_eseries)
    p.add_argument("--value", required=True)
    p.add_argument("--series", type=_series, default=argparse.SUPPRESS)
    p = command("thermal-vias", thermal_vias, _fmt_thermal_vias,
                optional=("drill", "plating_um", "thickness"))
    p.add_argument("--n", type=int, required=True)
    return top


def main(argv, out):
    try:
        args = vars(_parser().parse_args(argv))
    except SystemExit as e:  # argparse has already printed the message
        return e.code if isinstance(e.code, int) else 2
    func, fmt, as_json = args.pop("func"), args.pop("fmt"), args.pop("json")
    args.pop("topic")
    try:
        result = func(**args)
        if as_json:
            text = json.dumps(result, allow_nan=False)
        else:
            text = "\n".join([*fmt(result), result["basis"]])
    except (ValueError, ArithmeticError) as e:
        print(f"calc: {e}", file=sys.stderr)
        return 2
    print(text, file=out)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:], sys.stdout))
