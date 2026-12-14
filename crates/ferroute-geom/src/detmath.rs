// SPDX-License-Identifier: AGPL-3.0-only
//! Platform-independent transcendental functions for solver *decisions*.
//!
//! INV-DET-3: solver decisions depend only on IEEE-754 basic operations (`+ − × ÷ √`),
//! which are correctly rounded on every platform, never on the host `libm` (whose
//! `exp`/`pow`/`hypot` may differ in the last ulp between glibc, musl, macOS and MSVC).
//! The functions here are accurate to ~1e-15 relative error — plenty for annealing
//! acceptance tests — and bit-identical everywhere.

/// `e^x` for `x ∈ [-700, 700]` (clamped outside), using range reduction
/// `e^x = 2^k · e^r` with `|r| ≤ ln2/2` and a degree-13 Taylor polynomial.
#[must_use]
pub fn exp(x: f64) -> f64 {
    if x.is_nan() {
        return f64::NAN;
    }
    let x = x.clamp(-700.0, 700.0);
    const LN2: f64 = std::f64::consts::LN_2;
    let k = (x / LN2).round();
    let r = x - k * LN2;
    // Horner evaluation of Σ r^n / n!, n = 0..=13.
    let mut p = 1.0 / 6_227_020_800.0; // 1/13!
    let inv_fact = [
        1.0 / 479_001_600.0, // 1/12!
        1.0 / 39_916_800.0,
        1.0 / 3_628_800.0,
        1.0 / 362_880.0,
        1.0 / 40_320.0,
        1.0 / 5_040.0,
        1.0 / 720.0,
        1.0 / 120.0,
        1.0 / 24.0,
        1.0 / 6.0,
        0.5,
        1.0,
        1.0,
    ];
    for c in inv_fact {
        p = p * r + c;
    }
    // Multiply by 2^k exactly via repeated scaling (k is an integer in [-1010, 1010]).
    #[allow(clippy::cast_possible_truncation)]
    let mut k = k as i32;
    let mut v = p;
    while k > 0 {
        let s = k.min(512);
        v *= f64::from(2.0f32).powi(s);
        k -= s;
    }
    while k < 0 {
        let s = (-k).min(512);
        v /= f64::from(2.0f32).powi(s);
        k += s;
    }
    v
}

/// Natural logarithm for `x > 0` (`-∞` at 0, NaN below), IEEE-only: `x = m·2^k` with
/// `m ∈ [√½, √2)` taken from the bit pattern, then `ln m = 2·atanh(s)`, `s = (m−1)/(m+1)`,
/// summed to 24 odd terms (|s| ≤ 0.172, so the tail is far below f64 precision).
#[must_use]
pub fn ln(x: f64) -> f64 {
    if x.is_nan() || x < 0.0 {
        return f64::NAN;
    }
    if x == 0.0 {
        return f64::NEG_INFINITY;
    }
    if x.is_infinite() {
        return x;
    }
    // Normalise subnormals first.
    let (mut x, mut k) = (x, 0i32);
    if x < f64::MIN_POSITIVE {
        x *= 2f64.powi(64);
        k -= 64;
    }
    let bits = x.to_bits();
    #[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]
    let e = ((bits >> 52) & 0x7ff) as i32 - 1023;
    let mut m = f64::from_bits((bits & !(0x7ff << 52)) | (1023u64 << 52)); // m ∈ [1, 2)
    k += e;
    if m > std::f64::consts::SQRT_2 {
        m /= 2.0;
        k += 1;
    }
    let s = (m - 1.0) / (m + 1.0);
    let s2 = s * s;
    let mut term = s;
    let mut sum = 0.0;
    let mut n = 1.0;
    for _ in 0..24 {
        sum += term / n;
        term *= s2;
        n += 2.0;
    }
    f64::from(k) * std::f64::consts::LN_2 + 2.0 * sum
}

/// `x^y` for `x > 0` via [`exp`]/[`ln`] (IEEE-only).
#[must_use]
pub fn pow(x: f64, y: f64) -> f64 {
    exp(y * ln(x))
}

/// `sqrt(dx² + dy²)` with only correctly-rounded IEEE operations.
#[must_use]
pub fn hypot(dx: f64, dy: f64) -> f64 {
    (dx * dx + dy * dy).sqrt()
}

/// `atan(x)` with only IEEE `+ − × ÷ sqrt`: reflect to `[0, 1]`, halve the angle three
/// times (`atan x = 2·atan(x / (1 + √(1 + x²)))`), then a 13-term odd Taylor series.
#[must_use]
pub fn atan(x: f64) -> f64 {
    use std::f64::consts::FRAC_PI_2;
    if x.is_nan() {
        return x;
    }
    if x < 0.0 {
        return -atan(-x);
    }
    if x > 1.0 {
        return FRAC_PI_2 - atan(1.0 / x);
    }
    let mut t = x;
    for _ in 0..3 {
        t /= 1.0 + (1.0 + t * t).sqrt();
    }
    let t2 = t * t;
    let mut sum = 0.0;
    for k in (0..13).rev() {
        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
        sum = sum * t2 + sign / f64::from(2 * k + 1);
    }
    8.0 * t * sum
}

/// `atan2(y, x)` in `(−π, π]` built on [`atan`] (IEEE-only).
#[must_use]
pub fn atan2(y: f64, x: f64) -> f64 {
    use std::f64::consts::{FRAC_PI_2, PI};
    if x > 0.0 {
        atan(y / x)
    } else if x < 0.0 {
        if y >= 0.0 { atan(y / x) + PI } else { atan(y / x) - PI }
    } else if y > 0.0 {
        FRAC_PI_2
    } else if y < 0.0 {
        -FRAC_PI_2
    } else {
        0.0
    }
}

/// `acos(x)` for `x ∈ [−1, 1]` (NaN outside) as `atan2(√((1−x)(1+x)), x)` (IEEE-only).
#[must_use]
pub fn acos(x: f64) -> f64 {
    if !(-1.0..=1.0).contains(&x) {
        return f64::NAN;
    }
    atan2(((1.0 - x) * (1.0 + x)).sqrt(), x)
}

/// `(sin r, cos r)` for `|r| ≤ π/4` (a little beyond is fine): Taylor series to `r²¹`
/// and `r²⁰`, whose remainders are far below f64 precision there.
fn sin_cos_kernel(r: f64) -> (f64, f64) {
    let r2 = r * r;
    // Coefficients (−1)^k/(2k+1)! and (−1)^k/(2k)!, k = 10 down to 0, by IEEE divisions.
    let (mut s, mut c) = (0.0, 0.0);
    for k in (0..=10u32).rev() {
        let (n_s, n_c) = (2 * k + 1, 2 * k);
        let fact = |n: u32| (1..=n).fold(1.0, |f, i| f * f64::from(i));
        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
        s = s * r2 + sign / fact(n_s);
        c = c * r2 + sign / fact(n_c);
    }
    (r * s, c)
}

/// `(sin x, cos x)` from the reduced `(sin r, cos r)` of `x = q·π/2 + r`.
fn quadrant(q: f64, (s, c): (f64, f64)) -> (f64, f64) {
    #[allow(clippy::cast_possible_truncation)]
    match (q as i64).rem_euclid(4) {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    }
}

/// `(sin x, cos x)` with only IEEE `+ − × ÷`: `x = q·π/2 + r` with `|r| ≤ π/4` (π/2 in
/// two parts, the first with 33 significant bits, so `q·π/2` loses nothing for
/// `|x| < 2^19`; accurate to a few ulp there, deterministic everywhere), then the Taylor
/// series of `sin r` and `cos r`. NaN for non-finite `x`.
#[must_use]
pub fn sin_cos(x: f64) -> (f64, f64) {
    if !x.is_finite() {
        return (f64::NAN, f64::NAN);
    }
    // π/2 = PIO2_HI + PIO2_LO.
    const PIO2_HI: f64 = 1.570_796_326_734_125_6;
    const PIO2_LO: f64 = 6.077_100_506_506_192e-11;
    let q = (x * std::f64::consts::FRAC_2_PI).round();
    let r = (x - q * PIO2_HI) - q * PIO2_LO;
    quadrant(q, sin_cos_kernel(r))
}

/// `sin x` (see [`sin_cos`]).
#[must_use]
pub fn sin(x: f64) -> f64 {
    sin_cos(x).0
}

/// `cos x` (see [`sin_cos`]).
#[must_use]
pub fn cos(x: f64) -> f64 {
    sin_cos(x).1
}

/// `(sin, cos)` of an angle in degrees: reduced exactly in degrees (`d mod 360`, then the
/// nearest multiple of 90°), so multiples of 90° are exact and other angles lose only the
/// rounding of the radian conversion. NaN for non-finite `d`.
#[must_use]
pub fn sin_cos_deg(d: f64) -> (f64, f64) {
    if !d.is_finite() {
        return (f64::NAN, f64::NAN);
    }
    let d = d % 360.0;
    let q = (d / 90.0).round();
    let r = (d - 90.0 * q) * (std::f64::consts::PI / 180.0);
    quadrant(q, sin_cos_kernel(r))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn atan_family_matches_std() {
        let mut x = -40.0;
        while x <= 40.0 {
            assert!((atan(x) - x.atan()).abs() < 4e-16 * 8.0, "atan({x})");
            x += 0.0137;
        }
        for &(y, x) in &[
            (1.0, 1.0),
            (1.0, -1.0),
            (-1.0, -1.0),
            (-1.0, 1.0),
            (0.0, -1.0),
            (3.0, 0.0),
            (-3.0, 0.0),
            (0.0, 0.0),
            (1e-9, 1e9),
            (5.5, -0.25),
        ] {
            assert!((atan2(y, x) - f64::atan2(y, x)).abs() < 4e-15, "atan2({y}, {x})");
        }
        assert!(atan(f64::NAN).is_nan());
        assert_eq!(atan(f64::INFINITY), std::f64::consts::FRAC_PI_2);
    }

    #[test]
    fn ln_matches_std_and_inverts_exp() {
        for &x in &[1e-9, 0.001, 0.5, 1.0, 2.0, std::f64::consts::E, 10.0, 7.565, 1e6, 1e12] {
            let (a, b) = (ln(x), x.ln());
            assert!((a - b).abs() <= 1e-13 * b.abs().max(1.0), "x={x} {a} vs {b}");
            assert!((exp(ln(x)) - x).abs() <= 1e-12 * x, "x={x}");
        }
        assert!(ln(0.0).is_infinite() && ln(-1.0).is_nan());
    }

    #[test]
    fn pow_matches_std() {
        assert!((pow(7.565, 1.0 / 0.725) - 7.565f64.powf(1.0 / 0.725)).abs() < 1e-11);
        assert!((pow(10.0, 0.44) - 10f64.powf(0.44)).abs() < 1e-12);
    }

    #[test]
    fn exp_matches_std_closely() {
        let mut x = -50.0;
        while x <= 50.0 {
            let (a, b) = (exp(x), x.exp());
            assert!(((a - b) / b).abs() < 1e-13, "x={x} {a} vs {b}");
            x += 0.37;
        }
        assert_eq!(exp(0.0), 1.0);
        assert!(exp(-1000.0) > 0.0);
    }

    #[test]
    fn sin_cos_match_std() {
        let mut x = -100.0;
        while x <= 100.0 {
            let (s, c) = sin_cos(x);
            assert!((s - x.sin()).abs() < 1e-15 && (c - x.cos()).abs() < 1e-15, "x={x}");
            assert_eq!((sin(x), cos(x)), (s, c));
            x += 0.0173;
        }
        assert_eq!(sin_cos(0.0), (0.0, 1.0));
        let (s, c) = sin_cos(f64::NAN);
        assert!(s.is_nan() && c.is_nan());
    }

    #[test]
    fn sin_cos_of_degrees_match_std_and_are_exact_on_quadrants() {
        let mut d = -720.0;
        while d <= 720.0 {
            let (s, c) = sin_cos_deg(d);
            // The reference reduced mod 360° first (a large angle's radian conversion alone
            // is off by more than the tolerance).
            let r = (d % 360.0).to_radians();
            assert!((s - r.sin()).abs() < 2e-15 && (c - r.cos()).abs() < 2e-15, "d={d}");
            d += 0.7;
        }
        for (d, sc) in [(0.0, (0.0, 1.0)), (90.0, (1.0, 0.0)), (-90.0, (-1.0, 0.0))] {
            assert_eq!(sin_cos_deg(d), sc, "d={d}");
        }
        assert_eq!(sin_cos_deg(180.0).1, -1.0);
        assert_eq!(sin_cos_deg(270.0).0, -1.0);
    }

    #[test]
    fn acos_matches_std() {
        let mut x = -1.0;
        while x <= 1.0 {
            assert!((acos(x) - x.acos()).abs() < 2e-15, "x={x}");
            x += 0.0071;
        }
        assert_eq!(acos(1.0), 0.0);
        assert_eq!(acos(-1.0), std::f64::consts::PI);
        assert!(acos(1.5).is_nan());
    }
}
