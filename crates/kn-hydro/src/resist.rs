//! A displacement hull's calm-water resistance from its principal particulars (§4.2): the ITTC 1957 friction line
//! scaled by a form factor, and Holtrop & Mennen's regression for the wave-making part, whose steep rise towards hull
//! speed is the "hump" a displacement hull cannot push through.
//!
//! - [`hull`]: the particulars the formulas read, and the water they move through.
//! - [`measure`]: those particulars measured from the wetted shell, so a built hull needs nothing typed in.
//! - [`friction`]: the ITTC 1957 line and the viscous resistance `(1 + k) ½ ρ V² S (C_F + ΔC_F)`.
//! - [`wave`]: Holtrop & Mennen's form factor `1 + k₁` and wave-making resistance `R_W`, and an immersed
//!   transom's `R_TR`; [`resistance`] is the whole.

pub mod friction;
pub mod hull;
pub mod measure;
pub mod wave;

pub use friction::{friction_line, viscous};
pub use hull::{Hull, Water};
pub use measure::measure;
pub use wave::{form_factor, transom, wave_making};

use kn_units::{MetersPerSecond, Newtons};

/// The whole calm-water resistance of `hull` at `speed` through `water`, smooth: `R_V` with its form factor, `R_W` and
/// `R_TR`. Positive, against the motion.
#[must_use]
pub fn resistance(hull: &Hull, water: &Water, speed: MetersPerSecond) -> Newtons {
    viscous(hull, water, speed, form_factor(hull), 0.0) + wave_making(hull, water, speed) + transom(hull, water, speed)
}

#[cfg(test)]
mod tests;
