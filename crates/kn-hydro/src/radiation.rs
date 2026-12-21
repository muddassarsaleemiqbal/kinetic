//! A hull's wave radiation damping and its Cummins memory (§4.1).
//!
//! A hull heaving at `ω` makes waves that carry energy away on both sides; a section whose waves stand `Ā` times its
//! motion loses `ρ g² Ā² / ω³` per unit length (the waves' energy flux in deep water, `½ ρ g A²` at the group speed
//! `g/(2ω)` each side; J. N. Newman, *Marine Hydrodynamics*, MIT Press, 1977). For `Ā` this takes the closed form of
//! J. J. Jensen, A. E. Mansour and A. S. Olsen, "Estimation of ship motions using closed-form expressions", *Ocean
//! Engineering* 31(1), 2004, at zero speed: `Ā = 2 sin(k B/2) e^{−k T}` with `k = ω²/g`, a section's beam `B` and
//! draft `T`. It vanishes as `ω → 0` and `ω → ∞` and peaks near the section's own heave frequency.
//!
//! The memory `μ(t) = ∫ K(t − τ) ν(τ) dτ` (W. E. Cummins, "The impulse response function and ship motions",
//! *Schiffstechnik* 9, 1962) runs as one second-order filter per motion ([`Kernel`]; T. Perez and T. I. Fossen,
//! *Modeling, Identification and Control* 29(4), 2008). Summed over the stations, the heave curve fits the heave
//! filter and its `x²` moment the pitch filter; the heave–pitch cross term, sway and roll wait.

mod kernel;

#[cfg(test)]
mod tests;

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared};

use crate::HydroMesh;
use crate::strip::{Section, spaced};

pub use kernel::{Kernel, Memory};

/// A section's heave radiation damping per unit length, N·s/m², at `omega` rad/s for its waterline `beam` and its
/// `draft` (m), in water of `density` under `gravity`.
#[must_use]
pub fn damping(beam: f64, draft: f64, omega: f64, density: f64, gravity: f64) -> f64 {
    if omega <= 0.0 || beam <= 0.0 || draft <= 0.0 || gravity <= 0.0 {
        return 0.0;
    }
    let k = omega * omega / gravity;
    let ratio = 2.0 * det::sin(0.5 * k * beam) * det::exp(-k * draft);
    density * gravity * gravity * ratio * ratio / (omega * omega * omega)
}

/// A hull's radiation memory: its heave filter for the vertical speed of its body's origin, and its pitch filter for
/// the turn about its body's `z` (across), both in its own axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Radiation {
    /// Heave, force for speed.
    pub heave: Kernel,
    /// Pitch, moment for turn rate.
    pub pitch: Kernel,
}

impl Radiation {
    /// No memory.
    pub const NONE: Self = Self { heave: Kernel::NONE, pitch: Kernel::NONE };
}

/// The radiation memory of `shell`, upright and floating with its waterline at height `level` in its own axes, from
/// `stations` sections spaced evenly over its length, in water of `density` under `gravity`.
#[must_use]
pub fn radiation(
    shell: &HydroMesh,
    level: Meters,
    stations: u32,
    (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
) -> Radiation {
    let (rho, g) = (density.value(), gravity.value());
    let strips: Vec<(f64, f64, Section)> =
        spaced(shell, stations).map(|(x, width)| (x, width, Section::cut(shell, x, level.value()))).collect();
    let shallowest = strips.iter().map(|s| s.2.draft).filter(|&t| t > 0.0).fold(f64::INFINITY, f64::min);
    if !shallowest.is_finite() || g <= 0.0 {
        return Radiation::NONE;
    }
    // Past `ω² T/g = 15` the curve has fallen by `e^{−30}`.
    let top = det::sqrt(15.0 * g / shallowest);
    let sum = |omega: f64, power: i32| {
        strips.iter().map(|(x, w, s)| damping(s.beam, s.draft, omega, rho, g) * x.powi(power) * w).sum::<f64>()
    };
    Radiation { heave: Kernel::fit(|o| sum(o, 0), top), pitch: Kernel::fit(|o| sum(o, 2), top) }
}
