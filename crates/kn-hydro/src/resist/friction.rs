//! Skin friction: the ITTC 1957 model-ship correlation line (ITTC, *Proceedings of the 8th International Towing Tank
//! Conference*, Madrid, 1957; Molland, Turnock & Hudson 2017, §4.3), `C_F = 0.075 / (log₁₀ Re − 2)²`, with
//! `Re = V L / ν` floored at 10⁴ so a hull barely moving keeps a finite coefficient.

use kn_math::det;
use kn_units::{MetersPerSecond, Newtons};

use super::{Hull, Water};

/// The ITTC 1957 friction coefficient at Reynolds number `reynolds`.
#[must_use]
pub fn friction_line(reynolds: f64) -> f64 {
    let log = det::log10(det::max(reynolds, 1e4)) - 2.0;
    0.075 / (log * log)
}

/// The viscous resistance `(1 + k) ½ ρ V² S (C_F + ΔC_F)` of `hull` at `speed` through `water`, with form factor
/// `form` (`1 + k`, from [`super::form_factor`] or 1 for friction alone) and roughness allowance `roughness`
/// (`ΔC_F`, zero for a smooth hull). Positive, against the motion.
#[must_use]
pub fn viscous(hull: &Hull, water: &Water, speed: MetersPerSecond, form: f64, roughness: f64) -> Newtons {
    let v = speed.value().abs();
    let reynolds = water.density.value() * v * hull.length.value() / water.viscosity.value();
    let coefficient = friction_line(reynolds) + roughness;
    Newtons::new(form * 0.5 * water.density.value() * v * v * hull.wetted.value() * coefficient)
}
