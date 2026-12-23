// SPDX-License-Identifier: AGPL-3.0-only
//! Quasi-static 2-D field solver for microstrip and stripline cross-sections: the default
//! model of differential pairs and the reference of the closed formulas of this module.
//!
//! Boundary elements. The unknown is the charge on the faces of the rectangular trace,
//! constant per element, with elements graded toward the corners where it is singular. The
//! surroundings enter through the exact potential of a line charge, so only the trace is
//! discretised (no box, no mesh of the dielectric):
//!
//! * **Microstrip** (trace on a dielectric slab over a plane): with `K = (1−εr)/(1+εr)`,
//!   slab height `h` and the charge at height `y'` over the slab, the field in the air is
//!   that of the charge itself, an image `K` at `−y'` and images `−(1−K²)·K^(n−1)` at
//!   `−y'−2nh`, `n ≥ 1` (the reflection `(K−e)/(1−K·e)`, `e = exp(−2kh)`, expanded in `e`).
//! * **Stripline** (between planes at `0` and `b`):
//!   `ln[(sinh²X + sin²Y₋)/(sinh²X + sin²Y₊)]/2`, `X = πx/2b`, `Y∓ = π(y∓y')/2b`.
//!
//! The other trace of a pair is the mirror image with the same charge (even mode) or the
//! opposite one (odd mode). `C` with and without the dielectric gives `Z = η0/√(C·C_air)`
//! (`C` per `ε0`) and `εeff = C/C_air`. With [`FACE`] elements the discretisation error is
//! below 0.1 % for copper of real thickness and 0.4 % for `t = 0`. Solder mask and the
//! trapezoid shape of etched traces are not modelled.

use super::CoupledMicrostrip;
use crate::constraints::ETA0;
use ferroute_geom::Coord;
use ferroute_geom::detmath::{atan, exp, ln, sin_cos};
use std::f64::consts::PI;

/// Elements along each face of the trace.
const FACE: usize = 12;
/// Images weaker than this are left out.
const TINY: f64 = 1e-6;
/// Square of the distance, in half-lengths, from which an element counts as a point charge.
const FAR2: f64 = 900.0;

/// An axis-parallel boundary element: centre, half-length, and whether it runs along x.
#[derive(Clone, Copy)]
struct Element {
    x: f64,
    y: f64,
    half: f64,
    flat: bool,
}

impl Element {
    /// `∫ ln r` over the element moved to height `y`, from the point `(px, py)`.
    fn log_from(&self, px: f64, py: f64, y: f64) -> f64 {
        let (dx, dy) = (px - self.x, py - y);
        if self.flat { log_integral(dx, dy, self.half) } else { log_integral(dy, dx, self.half) }
    }
}

/// How the other trace of a pair is charged.
#[derive(Clone, Copy)]
enum Mode {
    Single,
    Even,
    Odd,
}

/// What surrounds the trace, lengths in units of the dielectric height.
enum Medium {
    /// The slab's image charges: weight and depth below the mirrored charge.
    Slab(Vec<(f64, f64)>),
    /// Planes at heights 0 and 1.
    Planes,
}

/// Impedance (Ω) and effective permittivity of a single microstrip of width `w` and copper
/// thickness `t` on a dielectric of height `h` and permittivity `er`. `None` for invalid
/// input.
#[must_use]
pub fn microstrip(w: Coord, h: Coord, t: Coord, er: f64) -> Option<(f64, f64)> {
    on_slab(w, None, h, t, er, Mode::Single)
}

/// Even and odd mode of two identical microstrips with edge gap `s`; other arguments as
/// for [`microstrip`].
#[must_use]
pub fn coupled_microstrip(
    w: Coord,
    s: Coord,
    h: Coord,
    t: Coord,
    er: f64,
) -> Option<CoupledMicrostrip> {
    let (z0e, eeff_e) = on_slab(w, Some(s), h, t, er, Mode::Even)?;
    let (z0o, eeff_o) = on_slab(w, Some(s), h, t, er, Mode::Odd)?;
    Some(CoupledMicrostrip { z0e, z0o, eeff_e, eeff_o })
}

/// Differential impedance `2·Z0o` (Ω) of [`coupled_microstrip`].
#[must_use]
pub fn microstrip_zdiff(w: Coord, s: Coord, h: Coord, t: Coord, er: f64) -> Option<f64> {
    on_slab(w, Some(s), h, t, er, Mode::Odd).map(|(z, _)| 2.0 * z)
}

/// Impedance (Ω) of a single stripline of width `w` and thickness `t` whose lower face lies
/// `below` over the lower of two planes `b` apart, in a dielectric `er`.
#[must_use]
pub fn stripline(w: Coord, below: Coord, b: Coord, t: Coord, er: f64) -> Option<f64> {
    between_planes(w, None, below, b, t, er, Mode::Single)
}

/// Even- and odd-mode impedance (Ω) of two identical striplines with edge gap `s`; other
/// arguments as for [`stripline`].
#[must_use]
pub fn coupled_stripline(
    w: Coord,
    s: Coord,
    below: Coord,
    b: Coord,
    t: Coord,
    er: f64,
) -> Option<(f64, f64)> {
    let z = |mode| between_planes(w, Some(s), below, b, t, er, mode);
    Some((z(Mode::Even)?, z(Mode::Odd)?))
}

/// Differential impedance `2·Z0o` (Ω) of striplines midway between the planes.
#[must_use]
pub fn stripline_zdiff(w: Coord, s: Coord, b: Coord, t: Coord, er: f64) -> Option<f64> {
    between_planes(w, Some(s), (b - t) / 2, b, t, er, Mode::Odd).map(|z| 2.0 * z)
}

/// `v` in units of `unit`.
#[allow(clippy::cast_precision_loss)]
fn ratio(v: Coord, unit: Coord) -> f64 {
    v as f64 / unit as f64
}

fn valid(w: Coord, s: Option<Coord>, h: Coord, t: Coord, er: f64) -> bool {
    w > 0 && h > 0 && t >= 0 && s.is_none_or(|s| s > 0) && er.is_finite() && er >= 1.0
}

fn on_slab(w: Coord, s: Option<Coord>, h: Coord, t: Coord, er: f64, m: Mode) -> Option<(f64, f64)> {
    if !valid(w, s, h, t, er) {
        return None;
    }
    let left = s.map_or(0.0, |s| ratio(s, h) / 2.0);
    let faces = faces(left, 0.0, ratio(w, h), ratio(t, h));
    let c = capacitance(&faces, &slab(er), m)?;
    let air = capacitance(&faces, &slab(1.0), m)?;
    Some((ETA0 / (c * air).sqrt(), c / air))
}

fn between_planes(
    w: Coord,
    s: Option<Coord>,
    below: Coord,
    b: Coord,
    t: Coord,
    er: f64,
    mode: Mode,
) -> Option<f64> {
    if !valid(w, s, b, t, er) || below <= 0 || below + t >= b || w > 100 * b {
        return None;
    }
    let left = s.map_or(0.0, |s| ratio(s, b) / 2.0);
    let faces = faces(left, ratio(below, b), ratio(w, b), ratio(t, b));
    let air = capacitance(&faces, &Medium::Planes, mode)?;
    Some(ETA0 / (er.sqrt() * air))
}

/// The images of a slab of height 1 and permittivity `er`.
fn slab(er: f64) -> Medium {
    let k = (1.0 - er) / (1.0 + er);
    let mut images = vec![(k, 0.0)];
    let (mut weight, mut depth) = (k * k - 1.0, 2.0);
    while weight.abs() > TINY {
        images.push((weight, depth));
        weight *= k;
        depth += 2.0;
    }
    images.retain(|i| i.0 != 0.0);
    Medium::Slab(images)
}

/// The elements of a trace `[left, left + w] × [low, low + t]` (one face for `t = 0`), finer
/// toward the corners (Chebyshev spacing).
#[allow(clippy::cast_precision_loss)]
fn faces(left: f64, low: f64, w: f64, t: f64) -> Vec<Element> {
    let at = |i: usize| (1.0 - sin_cos(PI * i as f64 / FACE as f64).1) / 2.0;
    let mut out = Vec::with_capacity(4 * FACE);
    for i in 0..FACE {
        let (mid, half) = (f64::midpoint(at(i), at(i + 1)), (at(i + 1) - at(i)) / 2.0);
        let (x, dx) = (left + w * mid, w * half);
        out.push(Element { x, y: low, half: dx, flat: true });
        if t > 0.0 {
            let (y, dy) = (low + t * mid, t * half);
            out.push(Element { x, y: low + t, half: dx, flat: true });
            out.push(Element { x: left, y, half: dy, flat: false });
            out.push(Element { x: left + w, y, half: dy, flat: false });
        }
    }
    out
}

/// Potential (times `−2π·ε0`) at `(x, y)` of the element `s` with unit charge density.
fn potential(x: f64, y: f64, s: &Element, medium: &Medium) -> f64 {
    let own = s.log_from(x, y, s.y);
    match medium {
        Medium::Slab(images) => {
            own + images.iter().map(|&(q, d)| q * s.log_from(x, y, -s.y - d)).sum::<f64>()
        }
        Medium::Planes => {
            // The charge and its nearest image in each plane exactly; what remains varies
            // slowly along the element (Simpson).
            let near = own - s.log_from(x, y, -s.y) - s.log_from(x, y, 2.0 - s.y);
            let rest = |along: f64| {
                let (sx, sy) = if s.flat { (s.x + along, s.y) } else { (s.x, s.y + along) };
                beyond_nearest(x - sx, y, sy)
            };
            near + (rest(-s.half) + 4.0 * rest(0.0) + rest(s.half)) * s.half / 3.0
        }
    }
}

/// Logarithmic potential between planes at heights 0 and 1 at horizontal distance `dx` and
/// height `y` from a charge at height `from`, less the charge itself and its nearest image
/// in each plane.
fn beyond_nearest(dx: f64, y: f64, from: f64) -> f64 {
    let e = exp(PI * dx.abs() / 2.0);
    let sinh = (e - 1.0 / e) / 2.0;
    let wave = |dy: f64| {
        let s = sin_cos(PI * dy / 2.0).0;
        sinh * sinh + s * s
    };
    let r2 = |dy: f64| dx * dx + dy * dy;
    let own = if r2(y - from) < 1e-18 { PI * PI / 4.0 } else { wave(y - from) / r2(y - from) };
    (ln(own) - ln(wave(y + from)) + ln(r2(y + from)) + ln(r2(y + from - 2.0))) / 2.0
}

/// Charge per `ε0` and volt on the trace.
fn capacitance(elements: &[Element], medium: &Medium, mode: Mode) -> Option<f64> {
    let mirror = match mode {
        Mode::Single => 0.0,
        Mode::Even => 1.0,
        Mode::Odd => -1.0,
    };
    let at = |p: &Element, s: &Element| {
        let own = potential(p.x, p.y, s, medium);
        let other = if mirror == 0.0 { 0.0 } else { mirror * potential(-p.x, p.y, s, medium) };
        -(own + other) / (2.0 * PI)
    };
    let row = |p: &Element| elements.iter().map(|s| at(p, s)).chain([1.0]).collect();
    let density = solve(elements.iter().map(row).collect())?;
    let c: f64 = density.iter().zip(elements).map(|(q, s)| 2.0 * q * s.half).sum();
    (c.is_finite() && c > 0.0).then_some(c)
}

/// `∫ ln √(ξ² + d²) dξ` over `ξ ∈ [a − half, a + half]`.
fn log_integral(a: f64, d: f64, half: f64) -> f64 {
    let r2 = a * a + d * d;
    if r2 > FAR2 * half * half {
        return ln(r2) * half;
    }
    let part = |x: f64| {
        let r2 = x * x + d * d;
        if r2 == 0.0 {
            return 0.0;
        }
        let angle = if d == 0.0 { 0.0 } else { d.abs() * atan(x / d.abs()) };
        x * ln(r2) / 2.0 - x + angle
    };
    part(a + half) - part(a - half)
}

/// Solution of the linear system of augmented `rows` (Gauss with partial pivoting).
fn solve(mut rows: Vec<Vec<f64>>) -> Option<Vec<f64>> {
    let n = rows.len();
    for c in 0..n {
        let pivot = (c..n).max_by(|&a, &b| rows[a][c].abs().total_cmp(&rows[b][c].abs()))?;
        rows.swap(c, pivot);
        if rows[c][c] == 0.0 {
            return None;
        }
        let (done, rest) = rows.split_at_mut(c + 1);
        let top = &done[c];
        for row in rest {
            let m = row[c] / top[c];
            for (v, t) in row[c..].iter_mut().zip(&top[c..]) {
                *v -= m * t;
            }
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let known: f64 = (r + 1..n).map(|j| rows[r][j] * x[j]).sum();
        x[r] = (rows[r][n] - known) / rows[r][r];
    }
    Some(x)
}
