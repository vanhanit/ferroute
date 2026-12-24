// SPDX-License-Identifier: AGPL-3.0-only
//! Narrow-strip stripline, and the width of a stripline anywhere between its planes.

use super::field;
use crate::constraints::{WIDTH_STEP, bisect};
use ferroute_geom::Coord;
use ferroute_geom::detmath::ln;

#[allow(clippy::cast_precision_loss)]
fn f(v: Coord) -> f64 {
    v as f64
}

/// Symmetric stripline impedance (Ω) for a **narrow** strip, `w/(b−t) < 0.35`: the round-wire
/// equivalent of Cohn/Wheeler as given in Wadell, *Transmission Line Design Handbook*
/// (1991) §4.3: `Z0 = 60/√εr · ln(4b/(π·d0))`,
/// `d0 = (w/2)·[1 + (t/πw)(1 + ln(4πw/t) + 0.551(t/w)²)]` (`d0 = w/2` at `t = 0`).
/// Joins the wide-strip formula of [`stripline_z0`] at `w/(b−t) = 0.35` (< 1 % step, tested).
/// The round-wire equivalence loses monotonicity once the strip is thinner than it is thick,
/// so `None` is returned for `w < t` as well as for `t/b ≥ 0.25` or invalid input.
#[must_use]
pub fn stripline_z0_narrow(w: Coord, b: Coord, t: Coord, er: f64) -> Option<f64> {
    if w <= 0 || b <= 0 || t < 0 || !(er.is_finite() && er >= 1.0) || 4 * t >= b {
        return None;
    }
    if w < t {
        return None;
    }
    let (wf, bf, tf) = (f(w), f(b), f(t));
    let d0 = if t == 0 {
        wf / 2.0
    } else {
        let r = tf / wf;
        wf / 2.0
            * (1.0
                + r / std::f64::consts::PI
                    * (1.0 + ln(4.0 * std::f64::consts::PI * wf / tf) + 0.551 * r * r))
    };
    let arg = 4.0 * bf / (std::f64::consts::PI * d0);
    (arg > 1.0).then(|| 60.0 / er.sqrt() * ln(arg))
}

/// Width (nm, a multiple of the width step, rounded **up**) at which a strip of thickness `t`
/// has impedance `z0_ohm` when it lies `above` below the upper of two planes `b` apart
/// ([`field::stripline`]). `None` if even the narrowest strip is below `z0_ohm`.
///
/// Inner layers of ordinary stack-ups are far from midway: 0.1 mm from one plane and 1.3 mm
/// from the other, 50 Ω takes 0.12 mm, and a strip midway between the two 0.58 mm.
#[must_use]
pub fn stripline_width_at(z0_ohm: f64, above: Coord, b: Coord, t: Coord, er: f64) -> Option<Coord> {
    if !(z0_ohm.is_finite() && z0_ohm > 0.0) {
        return None;
    }
    let low = |steps: Coord| {
        field::stripline(steps * WIDTH_STEP, above, b, t, er).is_some_and(|z| z <= z0_ohm)
    };
    // Doubling, then halving: the answer is a few steps, the search never leaves its scale.
    let most = 20 * b / WIDTH_STEP;
    let mut hi = 1;
    while !low(hi) {
        hi *= 2;
        if hi > most {
            return None;
        }
    }
    if hi == 1 {
        return None;
    }
    bisect(hi / 2, hi, low).map(|steps| steps * WIDTH_STEP)
}
