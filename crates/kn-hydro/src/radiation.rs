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
//! filter, as it acts on the hull at the middle of the waves it makes heaving, and its second moment about there the pitch filter.
//!
//! In sway and roll a section's waves are worked out on its Lewis form ([`across`]). At one frequency its two motions make one
//! wave between them, so it radiates as one place of it moved sideways would. The hull is given one such place for all of them:
//! where what its sway radiates together with its roll and its yaw is nothing on the whole. That place's sway and the
//! hull's yaw about it have a filter each, and its roll about it one for what the one place misses. These filters keep what the waves
//! add to the mass of a slow motion ([`Kernel::settled`]).

mod across;
mod kernel;

#[cfg(test)]
mod tests;

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared};

use crate::HydroMesh;
use crate::strip::{Section, spaced};

use across::Across;
pub use kernel::{Kernel, Memory};

/// The frequencies a section's sway and roll are worked out at.
const SPEEDS: u32 = 60;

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

/// A hull's radiation memory, in its body's own axes: its heave filter for the vertical speed `heaves` ahead of its origin, and its
/// pitch filter for the turn about its `z` (across); and its filters for the speed sideways (body `z`) at `sways` ahead of its origin and
/// over it, for its yaw (`y`) and for its roll (`x`).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Radiation {
    /// Heave, force for speed.
    pub heave: Kernel,
    /// Pitch, moment for turn rate.
    pub pitch: Kernel,
    /// Sway, force for speed.
    pub sway: Kernel,
    /// Yaw, moment for turn rate.
    pub yaw: Kernel,
    /// Roll, moment for turn rate.
    pub roll: Kernel,
    /// How far ahead heave goes by, m.
    pub heaves: f64,
    /// How far ahead and how high sway does, m.
    pub sways: [f64; 2],
}

impl Radiation {
    /// No memory.
    pub const NONE: Self = Self {
        heave: Kernel::NONE,
        pitch: Kernel::NONE,
        sway: Kernel::NONE,
        yaw: Kernel::NONE,
        roll: Kernel::NONE,
        heaves: 0.0,
        sways: [0.0; 2],
    };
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
    let sum = |omega: f64, about: f64, power: i32| {
        strips
            .iter()
            .map(|(x, w, s)| damping(s.beam, s.draft, omega, rho, g) * (x - about).powi(power) * w)
            .sum::<f64>()
    };
    let all = |power: i32| (1..=SPEEDS).map(|i| sum(top * f64::from(i) / f64::from(SPEEDS), 0.0, power)).sum::<f64>();
    let whole = all(0);
    let heaves = if whole > 0.0 { all(1) / whole } else { 0.0 };
    let sideways = sideways(&strips, (rho, g), level.value());
    Radiation {
        heave: Kernel::fit(|o| sum(o, heaves, 0), top),
        pitch: Kernel::fit(|o| sum(o, heaves, 2), top),
        heaves,
        ..sideways
    }
}

/// The sway, yaw and roll filters of the stations `strips`, each its place, its width and its section.
fn sideways(strips: &[(f64, f64, Section)], (rho, g): (f64, f64), level: f64) -> Radiation {
    let (long, deep) = strips
        .iter()
        .fold((0.0, 0.0), |(l, d), (_, w, s)| if s.draft > 0.0 { (l + w, d + w * s.draft) } else { (l, d) });
    // Past `ω² T/g = 8` for the mean draft the curves only fall off.
    let spacing = det::sqrt(8.0 * g * long / deep) / f64::from(SPEEDS);
    let mut known: Vec<(Section, Vec<Across>)> = Vec::new();
    let mut sums = vec![(Across::default(), [0.0; 2]); usize::try_from(SPEEDS).unwrap_or(0)];
    for (x, width, section) in strips {
        let curve = if let Some((_, curve)) = known.iter().find(|(s, _)| s == section) {
            curve.clone()
        } else {
            let of = |i: u32| {
                let omega = (f64::from(i) + 0.5) * spacing;
                across::across(section, omega * omega / g)
            };
            let curve: Vec<Across> = (0..SPEEDS).map(of).collect();
            known.push((*section, curve.clone()));
            curve
        };
        // Made for `ρ = g = 1`, where the frequency is `√k`.
        let by = rho * det::sqrt(g) * width;
        for ((sum, yaw), a) in sums.iter_mut().zip(curve) {
            sum.sway += a.sway * by;
            sum.both += a.both * by;
            sum.roll += a.roll * by;
            *yaw = [yaw[0] + a.sway * by * x, yaw[1] + a.sway * by * x * x];
        }
    }
    let total = |of: &dyn Fn(&Across) -> f64| sums.iter().map(|(a, _)| of(a)).sum::<f64>();
    let whole = total(&|a| a.sway);
    if whole <= 0.0 {
        return Radiation::NONE;
    }
    // Rolling, a place this far over the waterline goes sideways as much as makes the hull's waves.
    let up = total(&|a| a.both) / whole;
    let ahead = sums.iter().map(|(_, [first, _])| first).sum::<f64>() / whole;
    let fit = |curve: Vec<f64>| Kernel::settled(&curve, spacing);
    Radiation {
        sway: fit(sums.iter().map(|(a, _)| a.sway).collect()),
        yaw: fit(sums.iter().map(|(a, [first, second])| second - ahead * (2.0 * first - ahead * a.sway)).collect()),
        roll: fit(sums.iter().map(|(a, _)| (a.roll - up * (2.0 * a.both - up * a.sway)).max(0.0)).collect()),
        sways: [ahead, level + up],
        ..Radiation::NONE
    }
}
