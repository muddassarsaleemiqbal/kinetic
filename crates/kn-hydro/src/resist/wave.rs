//! Holtrop & Mennen's statistical resistance regression for displacement hulls (J. Holtrop and G. G. J. Mennen, "An
//! approximate power prediction method", *International Shipbuilding Progress* 29 (335), 1982): the form factor
//! `1 + k₁` on the friction line, and the wave-making resistance
//!
//! `R_W = c₁ c₅ ∇ ρ g exp(m₁ Fn^(−0.9) + m₂ cos(λ Fn^(−2)))`,
//!
//! whose `exp(m₁ Fn^(−0.9))` grows steeply towards `Fn ≈ 0.4` (hull speed, where the hull's own bow wave is as long as
//! the hull) and whose cosine term gives the humps and hollows below it. The bulbous-bow factor `c₂` is 1, as a built
//! hull has no bulb, and the paper's piecewise coefficients for slender and full hulls are kept. It holds up to `Fn` 0.4.
//! Carried on past that it goes on climbing, to a hull's whole weight at `Fn` 1; the waves of a hull driven over its hump
//! cost a tenth of it. From 0.55 the resistance is Holtrop's later fit to fast hulls (J. Holtrop, "A statistical
//! re-analysis of resistance and propulsion data", *International Shipbuilding Progress* 31 (363), 1984),
//!
//! `R_W = c₁₇ c₅ ∇ ρ g exp(m₃ Fn^(−0.9) + m₄ cos(λ Fn^(−2)))`,
//!
//! and between the two it runs straight, as that paper has it.
//!
//! The regression was made from hulls of `C_P` 0.55 to 0.85 with their centre of buoyancy within 5 % of mid-length, and it
//! runs away past them: a box's `C_P` of 1, or a full hull whose bow alone is fine, leaves it no run aft and a form
//! factor of fifty or no end at all. A built hull can be any shape, so one outside is read at the nearest edge.
//!
//! [`transom`] is the paper's pressure drag of an immersed transom, `R_TR = ½ ρ V² A_T c₆` with
//! `c₆ = 0.2 (1 − 0.2 Fn_T)` and `Fn_T = V / √(2 g A_T / (B + B C_WP))`: gone once the water leaves it clean at 5.

use kn_math::det;
use kn_units::{MetersPerSecond, Newtons};

use super::{Hull, Water};

/// A base kept positive before a fractional power.
fn positive(x: f64) -> f64 {
    det::max(x, 1e-9)
}

/// `hull` with its form at the nearest edge of the hulls the regression was made from.
fn fitted(hull: &Hull) -> Hull {
    Hull {
        prismatic: det::clamp(hull.prismatic, 0.55, 0.85),
        waterplane: det::clamp(hull.waterplane, 0.55, 0.95),
        centre: det::clamp(hull.centre, -5.0, 5.0),
        ..*hull
    }
}

/// The run length `L_R = L (1 − C_P + 0.06 C_P lcb / (4 C_P − 1))`.
fn run(hull: &Hull) -> f64 {
    let cp = hull.prismatic;
    hull.length.value() * (1.0 - cp + 0.06 * cp * hull.centre / positive(4.0 * cp - 1.0))
}

/// Holtrop & Mennen's form factor `1 + k₁` for a hull of normal stern shape.
#[must_use]
pub fn form_factor(hull: &Hull) -> f64 {
    let hull = &fitted(hull);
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

/// The most lengths to a draught of the hulls the regression was made from: 15 beams long by 4 draughts broad. Past 100 or so
/// `m₁` would turn about, and a flat hull that came to rest would meet waves without end (`docs/decisions.md` §1361).
const SHALLOWEST: f64 = 60.0;

/// `m₁`, the coefficient of `Fn^(−0.9)`.
fn m1(hull: &Hull) -> f64 {
    let (l, b, t, v) = (hull.length.value(), hull.beam.value(), hull.draft.value(), hull.volume.value());
    let cp = hull.prismatic;
    let c16 = if cp < 0.8 { 8.07981 * cp - 13.8673 * cp * cp + 6.984388 * cp * cp * cp } else { 1.73014 - 0.7067 * cp };
    0.0140407 * det::min(l / positive(t), SHALLOWEST)
        - 1.75254 * det::pow(positive(v), 1.0 / 3.0) / l
        - 4.79323 * b / l
        - c16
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
    let hull = &fitted(hull);
    let fn_ = hull.froude(MetersPerSecond::new(speed.value().abs()), water.gravity);
    if fn_ <= 0.0 || !fn_.is_finite() {
        return Newtons::new(0.0);
    }
    let weight = hull.volume.value() * water.density.value() * water.gravity.value();
    let share = if fn_ <= SLOW {
        slow(hull, fn_)
    } else if fn_ >= FAST {
        fast(hull, fn_)
    } else {
        let (low, high) = (slow(hull, SLOW), fast(hull, FAST));
        low + (high - low) * (fn_ - SLOW) / (FAST - SLOW)
    };
    Newtons::new(c5(hull) * weight * share)
}

/// The Froude numbers up to which the 1982 regression holds and from which the 1984 one does.
const SLOW: f64 = 0.4;
const FAST: f64 = 0.55;

/// `c₅`, what an immersed transom takes from the wave making.
fn c5(hull: &Hull) -> f64 {
    1.0 - 0.8 * hull.transom.value() / positive(hull.beam.value() * hull.draft.value() * hull.midship)
}

/// `λ`, how the bow's and the stern's waves meet.
fn meeting(hull: &Hull) -> f64 {
    let ratio = hull.length.value() / hull.beam.value();
    if ratio < 12.0 { 1.446 * hull.prismatic - 0.03 * ratio } else { 1.446 * hull.prismatic - 0.36 }
}

/// The wave-making resistance over the weight and `c₅` at Froude number `fn_` below [`SLOW`].
fn slow(hull: &Hull, fn_: f64) -> f64 {
    let m2 = c15(hull) * hull.prismatic * hull.prismatic * det::exp(-0.1 / (fn_ * fn_));
    c1(hull) * det::exp(m1(hull) * det::pow(fn_, -0.9) + m2 * det::cos(meeting(hull) / (fn_ * fn_)))
}

/// The same above [`FAST`].
fn fast(hull: &Hull, fn_: f64) -> f64 {
    let (l, b, t, v) = (hull.length.value(), hull.beam.value(), hull.draft.value(), hull.volume.value());
    let c17 = 6_919.3
        * det::pow(positive(hull.midship), -1.3346)
        * det::pow(positive(v / (l * l * l)), 2.00977)
        * det::pow(positive(l / b - 2.0), 1.40692);
    let m3 = -7.2035 * det::pow(positive(b / l), 0.326_869) * det::pow(positive(t / b), 0.605_375);
    let m4 = 0.4 * c15(hull) * det::exp(-0.034 * det::pow(fn_, -3.29));
    c17 * det::exp(m3 * det::pow(fn_, -0.9) + m4 * det::cos(meeting(hull) / (fn_ * fn_)))
}

/// The pressure drag of `hull`'s immersed transom at `speed` through `water`: positive, against the motion.
#[must_use]
pub fn transom(hull: &Hull, water: &Water, speed: MetersPerSecond) -> Newtons {
    let (v, area) = (speed.value().abs(), hull.transom.value());
    if area <= 0.0 {
        return Newtons::new(0.0);
    }
    let depth = area / positive(hull.beam.value() * (1.0 + hull.waterplane));
    let froude = v / det::sqrt(2.0 * water.gravity.value() * depth);
    let c6 = 0.2 * (1.0 - 0.2 * det::min(froude, 5.0));
    Newtons::new(0.5 * water.density.value() * v * v * area * c6)
}
