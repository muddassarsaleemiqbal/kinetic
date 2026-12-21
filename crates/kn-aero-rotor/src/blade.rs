//! A rotor's blades: their size, twist and section, and where along them the air is read (§4.2).

#[cfg(test)]
mod tests;

use core::f64::consts::PI;

use kn_aero_surface::Section;
use kn_units::{Meters, Radians};

/// The 3-D correction to the section's lift slope (§4.2, AERO-04b).
///
/// Plain blade-element momentum over-predicts the thrust Caradonna and Tung measured on a two-bladed model rotor
/// (NASA TM-81232, 1981) by about a quarter at a fixed collective: the close tip vortex of a high-solidity rotor, which
/// the method leaves out. One factor on the lift slope, fitted once to their 8° and 12° cases with the section's
/// compressibility on, brings both within 4 % (decision §275). The fit is this project's, not a published constant;
/// their 5° case stays 16 % high, where a collective offset of about 1° would serve better than a slope.
pub const MEASURED_SLOPE: f64 = 0.70;

/// The blades' built-in twist, as pitch along the span.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Twist {
    /// Pitch changes linearly from root to tip by this much over the whole radius (negative: washout).
    Linear(Radians),
    /// Ideal twist, pitch inversely proportional to radius: in hover it gives uniform inflow (Leishman 2006 §3.3.4).
    Ideal,
}

/// A rotor's blades, all alike: rectangular in plan, with the section the same along the span.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Blade {
    /// Radius from the shaft to the tip.
    pub radius: Meters,
    /// Chord, the same along the span.
    pub chord: Meters,
    /// How many blades.
    pub count: u32,
    /// Where the lifting part starts, as a fraction of the radius (the root cut-out).
    pub root: f64,
    /// The blade's built-in twist.
    pub twist: Twist,
    /// The airfoil, before [`Blade::slope`] is applied.
    pub section: Section,
    /// The factor on the section's lift slope; [`MEASURED_SLOPE`] for a rotor, 1 for the inviscid check.
    pub slope: f64,
}

/// Eight-point Gauss–Legendre nodes and weights on `[−1, 1]` (Abramowitz and Stegun 1964, table 25.4).
const GAUSS: [(f64, f64); 8] = [
    (-0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
    (-0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
    (-0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (-0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
    (0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
];

impl Blade {
    /// The rotor's solidity `σ = N c / (π R)`.
    #[must_use]
    pub fn solidity(&self) -> f64 {
        f64::from(self.count) * self.chord.value() / (PI * self.radius.value())
    }

    /// The disc's area `π R²`, m².
    #[must_use]
    pub fn disc(&self) -> f64 {
        PI * self.radius.value() * self.radius.value()
    }

    /// The blade's pitch at radius fraction `r` for collective `collective`, which is the pitch at 0.75 R.
    #[must_use]
    pub fn pitch(&self, collective: Radians, r: f64) -> f64 {
        match self.twist {
            Twist::Linear(twist) => collective.value() + twist.value() * (r - 0.75),
            Twist::Ideal => collective.value() * 0.75 / kn_math::det::max(r, 1.0e-6),
        }
    }

    /// The section the blade flies, with the lift slope corrected.
    #[must_use]
    pub fn effective(&self) -> Section {
        Section { lift_slope: self.section.lift_slope * self.slope, ..self.section }
    }

    /// The stations the blade is read at: `(r, weight)` with the radius as a fraction of `R` and the weights summing
    /// to the lifting span `1 − r₀`, eight Gauss–Legendre points (§4.2's `N_r = 8`).
    pub(crate) fn stations(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        span(&GAUSS, self.root, 1.0)
    }
}

/// Two-point Gauss–Legendre nodes and weights on `[−1, 1]`, `±1/√3` (Abramowitz and Stegun 1964, table 25.4).
pub(crate) const GAUSS_2: [(f64, f64); 2] = [(-0.577_350_269_189_625_8, 1.0), (0.577_350_269_189_625_8, 1.0)];

/// The eight-point rule.
pub(crate) const GAUSS_8: &[(f64, f64)] = &GAUSS;

/// A Gauss–Legendre `rule` mapped onto `[from, to]`: `(r, weight)` with the weights summing to `to − from`.
pub(crate) fn span(rule: &[(f64, f64)], from: f64, to: f64) -> impl Iterator<Item = (f64, f64)> + '_ {
    let half = 0.5 * (to - from);
    rule.iter().map(move |&(x, w)| (from + half * (x + 1.0), half * w))
}
