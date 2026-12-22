//! A hull's added mass by strip theory from its own sections (§4.1).
//!
//! The upright hull is cut at stations along its length (body `x`); each submerged section gives its waterline beam
//! `B`, draft `T` and area `A` ([`section`]). Lewis's conformal map `z = M (ζ + a₁/ζ + a₃/ζ³)` fitted to the
//! beam-to-draft ratio `H = B/(2T)` and the area coefficient `σ = A/(B T)` gives
//! `C₁ = 3 + 4σ/π + (1 − 4σ/π) ((H − 1)/(H + 1))²`, `a₃ = (3 − C₁ + √(9 − 2 C₁)) / C₁`,
//! `a₁ = (H − 1)(1 + a₃)/(H + 1)` (F. M. Lewis, "The inertia of the water surrounding a vibrating ship", *SNAME
//! Transactions* 37, 1929; J. M. J. Journée and W. W. Massie, *Offshore Hydromechanics*, Delft University of
//! Technology, 2001). A section's added mass is half
//! its double body's in unbounded water: per unit length, heave `a₃₃ = (π/8) ρ B² C_v` and sway
//! `a₂₂ = (π/2) ρ T² C_h`, with `C_v = ((1 + a₁)² + 3a₃²)/(1 + a₁ + a₃)²` and `C_h = ((1 − a₁)² + 3a₃²)/(1 − a₁ + a₃)²`
//! (a half-immersed circle gives `½ ρ π R²` both ways). Integrated along the length (Salvesen, Tuck and Faltinsen,
//! "Ship motions and sea loads", *SNAME Transactions* 78, 1970) they give heave, sway, roll, pitch and yaw and their
//! couplings about the body's origin (roll, and surge, which strip theory leaves out, are `roll`'s).
//!
//! In heave the double body squeezes, its surface a node of the potential, which is the limit of quick motions. In sway
//! and roll it moves as one, its surface a wall, which is the limit of slow ones: a boat's manoeuvres and the start of
//! its roll. No memory of the waves they make is kept for those two, so the slow limit is the one that stands alone.
//!
//! A hull under way leaves behind the water its last section set moving: where it ends in a transom, that section's
//! added mass carries momentum off into the wake, Salvesen, Tuck and Faltinsen's transom terms, for which [`ends`] gives
//! the hull's end sections.
//!
//! Lewis forms cannot fit every `(H, σ)`; outside their range the root is taken at zero, the nearest form.

mod roll;
mod section;

#[cfg(test)]
mod tests;

use core::f64::consts::PI;

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared};

use crate::{HydroMesh, wet};

pub use section::Section;

/// A section's Lewis coefficients `(a₁, a₃)` for its beam-to-draft ratio `H = B/(2T)` and area coefficient `σ`.
#[must_use]
pub fn lewis(ratio: f64, sigma: f64) -> (f64, f64) {
    let k = 4.0 * sigma / PI;
    let q = (ratio - 1.0) / (ratio + 1.0);
    let c1 = 3.0 + k + (1.0 - k) * q * q;
    let a3 = (3.0 - c1 + det::sqrt((9.0 - 2.0 * c1).max(0.0))) / c1;
    (q * (1.0 + a3), a3)
}

/// A section's heave and sway added mass per unit length, kg/m, in water of `density`.
#[must_use]
pub fn sectional(section: &Section, density: f64) -> (f64, f64) {
    let (b, t) = (section.beam, section.draft);
    if b <= 0.0 || t <= 0.0 {
        return (0.0, 0.0);
    }
    let (a1, a3) = lewis(b / (2.0 * t), section.area / (b * t));
    let cubic = 3.0 * a3 * a3;
    let vertical = ((1.0 + a1) * (1.0 + a1) + cubic) / ((1.0 + a1 + a3) * (1.0 + a1 + a3));
    let across = ((1.0 - a1) * (1.0 - a1) + cubic) / ((1.0 - a1 + a3) * (1.0 - a1 + a3));
    (PI / 8.0 * density * b * b * vertical, PI / 2.0 * density * t * t * across)
}

/// A hull's added mass about its body's origin, the body's axes: `mass` the force for the
/// origin's acceleration, `coupling` the force for the angular acceleration, `inertia` the moment for the angular
/// acceleration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AddedMass {
    /// kg.
    pub mass: DMat3,
    /// kg·m.
    pub coupling: DMat3,
    /// kg·m².
    pub inertia: DMat3,
}

/// The added mass of `shell`, upright and floating with its waterline at height `level` in its own axes, from
/// `stations` sections spaced evenly over its length (the midpoint rule), in water of `density`.
#[must_use]
pub fn added_mass(shell: &HydroMesh, level: Meters, stations: u32, density: KilogramsPerCubicMeter) -> AddedMass {
    let rho = density.value();
    let mut sum = AddedMass { mass: DMat3::ZERO, coupling: DMat3::ZERO, inertia: DMat3::ZERO };
    let (mut length, mut volume, mut moment) = (0.0, 0.0, 0.0);
    for (x, width) in spaced(shell, stations) {
        let section = Section::cut(shell, x, level.value());
        let (a33, a22) = sectional(&section, rho);
        let (a44, a24) = roll::rolling(&section, rho);
        let at = DVec3::new(x, level.value(), 0.0);
        let (heave, sway) = (Way::along(DVec3::Y, at), Way::along(DVec3::Z, at));
        let turn = Way { push: DVec3::ZERO, turn: DVec3::X };
        sum.add(a33 * width, heave, heave);
        sum.add(a22 * width, sway, sway);
        sum.add(a44 * width, turn, turn);
        sum.add(a24 * width, sway, turn);
        sum.add(a24 * width, turn, sway);
        if section.area > 0.0 {
            length += width;
            volume += section.area * width;
            moment += section.area * width * section.draft;
        }
    }
    if volume > 0.0 {
        // About the middle of the depth, weighed by the sections' areas.
        let ahead = Way::along(DVec3::X, DVec3::new(0.0, level.value() - 0.5 * moment / volume, 0.0));
        sum.add(roll::surging(length, volume) * rho * volume, ahead, ahead);
    }
    sum
}

/// One way the water is moved, by the body's velocity and turning rate: how much of each goes into it.
#[derive(Clone, Copy)]
struct Way {
    push: DVec3,
    turn: DVec3,
}

impl Way {
    /// The motion along the unit vector `n` of the point `at`.
    fn along(n: DVec3, at: DVec3) -> Self {
        Self { push: n, turn: at.cross(n) }
    }
}

impl AddedMass {
    /// Adds the force `mass` that the way `on` feels for a unit acceleration the way `by`.
    fn add(&mut self, mass: f64, on: Way, by: Way) {
        let outer = |a: DVec3, b: DVec3| DMat3::from_cols(a * b.x, a * b.y, a * b.z) * mass;
        self.mass += outer(on.push, by.push);
        self.coupling += outer(on.push, by.turn);
        self.inertia += outer(on.turn, by.turn);
    }
}

/// One end of a hull: its place along the hull and the heave and sway added mass per unit length of its section there.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct End {
    /// Along the body's `x`, m.
    pub at: f64,
    /// Heave, kg/m.
    pub heave: f64,
    /// Sway, kg/m.
    pub sway: f64,
}

/// The aft and the fore end of `shell`, upright and floating with its waterline at height `level` in its own axes, in
/// water of `density`: their sections cut a thousandth of the length inside. A pointed end's are next to nothing.
#[must_use]
pub fn ends(shell: &HydroMesh, level: Meters, density: KilogramsPerCubicMeter) -> [End; 2] {
    let (low, high) =
        shell.vertices().iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(v.x), h.max(v.x)));
    if high <= low {
        return [End::default(); 2];
    }
    let inside = 1e-3 * (high - low);
    [(low, low + inside), (high, high - inside)].map(|(at, cut)| {
        let (heave, sway) = sectional(&Section::cut(shell, cut, level.value()), density.value());
        End { at, heave, sway }
    })
}

/// The midpoints of `count` stations spaced evenly over `shell`'s length (body `x`), each with its width; none for a
/// shell with no length.
pub(crate) fn spaced(shell: &HydroMesh, count: u32) -> impl Iterator<Item = (f64, f64)> {
    let (low, high) =
        shell.vertices().iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(v.x), h.max(v.x)));
    let (count, width) = if count == 0 || high <= low { (0, 0.0) } else { (count, (high - low) / f64::from(count)) };
    (0..count).map(move |i| (low + (f64::from(i) + 0.5) * width, width))
}

/// The height in its own axes at which `shell`, upright, displaces `volume`: halved 60 times between its lowest and
/// highest points. A volume beyond the shell's gives its top.
#[must_use]
pub fn waterline(shell: &HydroMesh, volume: CubicMeters) -> Meters {
    let (mut low, mut high) =
        shell.vertices().iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(v.y), h.max(v.y)));
    if high < low {
        return Meters::new(0.0);
    }
    let water = (KilogramsPerCubicMeter::new(1.0), MetersPerSecondSquared::new(1.0));
    for _ in 0..60 {
        let mid = 0.5 * (low + high);
        let wetted = wet(shell, (DVec3::ZERO, DQuat::IDENTITY), water, &|_| Meters::new(mid), DVec3::ZERO);
        if wetted.volume.value() < volume.value() {
            low = mid;
        } else {
            high = mid;
        }
    }
    Meters::new(0.5 * (low + high))
}
