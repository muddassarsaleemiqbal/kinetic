//! Holtrop & Mennen's statistical resistance regression for displacement hulls (J. Holtrop and G. G. J. Mennen, "An
//! approximate power prediction method", *International Shipbuilding Progress* 29 (335), 1982): the form factor
//! `1 + k₁` on the friction line, and the wave-making resistance
//!
//! `R_W = c₁ c₅ ∇ ρ g exp(m₁ Fn^(−0.9) + m₂ cos(λ Fn^(−2)))`,
//!
//! whose `exp(m₁ Fn^(−0.9))` grows steeply towards `Fn ≈ 0.4` (hull speed, where the hull's own bow wave is as long as
//! the hull) and whose cosine term gives the humps and hollows below it. The bulbous-bow factor `c₂` is 1, as a built
//! hull has no bulb; the regression covers `Fn` up to about 0.45, and is kept beyond it as the displacement hull's
//! resistance until planing lift (§4.3) takes over. The same paper's piecewise coefficients for slender and full hulls
//! are kept.

use kn_math::det;
use kn_units::{MetersPerSecond, Newtons};

use super::{Hull, Water};

/// A base kept positive before a fractional power.
fn positive(x: f64) -> f64 {
    det::max(x, 1e-9)
}

/// The run length `L_R = L (1 − C_P + 0.06 C_P lcb / (4 C_P − 1))`.
fn run(hull: &Hull) -> f64 {
    let cp = hull.prismatic;
    hull.length.value() * (1.0 - cp + 0.06 * cp * hull.centre / positive(4.0 * cp - 1.0))
}

/// Holtrop & Mennen's form factor `1 + k₁` for a hull of normal stern shape.
#[must_use]
pub fn form_factor(hull: &Hull) -> f64 {
    let (l, b, t, v) = (hull.length.value(), hull.beam.value(), hull.draft.value(), hull.volume.value());
    0.93 + 0.4871
        * det::pow(positive(b / l), 1.0681)
        * det::pow(positive(t / l), 0.4611)
        * det::pow(positive(l / run(hull)), 0.1216)
        * det::pow(positive(l * l * l / v), 0.3649)
        * det::pow(positive(1.0 - hull.prismatic), -0.6042)
}

/// The half angle of entrance `i_E`, degrees, from the paper's regression on the particulars.
fn entrance(hull: &Hull) -> f64 {
    let (l, b, v) = (hull.length.value(), hull.beam.value(), hull.volume.value());
    let exponent = det::pow(positive(l / b), 0.80856)
        * det::pow(positive(1.0 - hull.waterplane), 0.30484)
        * det::pow(positive(1.0 - hull.prismatic - 0.0225 * hull.centre), 0.6367)
        * det::pow(positive(run(hull) / b), 0.34574)
        * det::pow(positive(100.0 * v / (l * l * l)), 0.16302);
    1.0 + 89.0 * det::exp(-exponent)
}

/// `c₁`, from the beam-length ratio, the draft-beam ratio and the angle of entrance.
fn c1(hull: &Hull) -> f64 {
    let (l, b, t) = (hull.length.value(), hull.beam.value(), hull.draft.value());
    let ratio = b / l;
    let c7 = if ratio < 0.11 {
        0.229577 * det::pow(positive(ratio), 1.0 / 3.0)
    } else if ratio < 0.25 {
        ratio
    } else {
        0.5 - 0.0625 / ratio
    };
    2_223_105.0
        * det::pow(positive(c7), 3.78613)
        * det::pow(positive(t / b), 1.07961)
        * det::pow(positive(90.0 - entrance(hull)), -1.37565)
}

/// `m₁`, the coefficient of `Fn^(−0.9)`.
fn m1(hull: &Hull) -> f64 {
    let (l, b, t, v) = (hull.length.value(), hull.beam.value(), hull.draft.value(), hull.volume.value());
    let cp = hull.prismatic;
    let c16 = if cp < 0.8 { 8.07981 * cp - 13.8673 * cp * cp + 6.984388 * cp * cp * cp } else { 1.73014 - 0.7067 * cp };
    0.0140407 * l / t - 1.75254 * det::pow(positive(v), 1.0 / 3.0) / l - 4.79323 * b / l - c16
}

/// `c₁₅`, which scales the cosine term with slenderness `L³ / ∇`.
fn c15(hull: &Hull) -> f64 {
    let (l, v) = (hull.length.value(), hull.volume.value());
    let slenderness = l * l * l / positive(v);
    if slenderness < 512.0 {
        -1.69385
    } else if slenderness > 1726.91 {
        0.0
    } else {
        -1.69385 + (l / det::pow(positive(v), 1.0 / 3.0) - 8.0) / 2.36
    }
}

/// The wave-making resistance of `hull` at `speed` through `water`: positive, against the motion; zero at rest.
#[must_use]
pub fn wave_making(hull: &Hull, water: &Water, speed: MetersPerSecond) -> Newtons {
    let fn_ = hull.froude(MetersPerSecond::new(speed.value().abs()), water.gravity);
    if fn_ <= 0.0 || !fn_.is_finite() {
        return Newtons::new(0.0);
    }
    let (l, b) = (hull.length.value(), hull.beam.value());
    let cp = hull.prismatic;
    let lambda = if l / b < 12.0 { 1.446 * cp - 0.03 * l / b } else { 1.446 * cp - 0.36 };
    let m2 = c15(hull) * cp * cp * det::exp(-0.1 / (fn_ * fn_));
    let c5 = 1.0 - 0.8 * hull.transom.value() / positive(b * hull.draft.value() * hull.midship);
    let weight = hull.volume.value() * water.density.value() * water.gravity.value();
    let shape = m1(hull) * det::pow(fn_, -0.9) + m2 * det::cos(lambda / (fn_ * fn_));
    Newtons::new(c1(hull) * c5 * weight * det::exp(shape))
}
