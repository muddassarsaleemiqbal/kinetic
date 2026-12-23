//! A hydrofoil's section near the surface (`docs/catalogue/aero.md`, `wing`, the marine variant).
//!
//! Under water a wing is a wing: `2π` for each radian over its span's own downwash. Three things are the water's.
//!
//! - **The surface over it.** At a foil's speeds the surface cannot rise to it in time and mirrors it with its lift turned over, so the nearer
//!   it runs the less it lifts, down to half: `(1 + 16 (h/c)²) / (2 + 16 (h/c)²)` (S. Hough and J. Moran, J. Ship Res. 13, 1969; O. Faltinsen,
//!   *Hydrodynamics of High-Speed Marine Vehicles*, 2005, §6.8), and its downwash grows by the biplane's `1 / (1 + 12 h/s)`
//!   (S. Hoerner, *Fluid-Dynamic Drag*, 1965, ch. 11).
//! - **Vapour.** The least pressure on a section `t` thick carrying `C_L` evenly along itself is `(1 + t + C_L / 4)² − 1` of the flow's own under
//!   the still water's (I. Abbott and A. von Doenhoff, *Theory of Wing Sections*, 1959, ch. 4). Where that passes what stands between the
//!   water and its vapour, `σ`, a cavity opens on its back and it lifts no more, whatever its angle, until it is worth more as a plate with
//!   its whole back in vapour.
//! - **Air.** A plate with a cavity all along its back, its own pressure `σ` under the water's, carries on its face alone
//!   `C_N = 2π sin α / (4 + π sin α) · (1 + σ)` (Rayleigh, 1876; H. Lamb, *Hydrodynamics*, 6th ed., §77), a quarter of a wing's slope. Air
//!   sucked down from the surface is such a cavity with nothing under the water's pressure but its depth.

#[cfg(test)]
mod tests;

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Pascals, Radians};

use crate::Water;

/// Sea water's vapour pressure at 15 °C and the air's over the sea, Pa.
const VAPOUR: f64 = 1_700.0;
const AIR: f64 = 101_325.0;
/// The friction on both its sides and its form, of its area, at a runabout's foils' Reynolds numbers (Hoerner 1965, ch. 6).
const SKIN: f64 = 0.008;

/// A foil's section.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Foil {
    /// Its chord.
    pub chord: Meters,
    /// Its thickness over its chord.
    pub thick: f64,
    /// Its angle of no lift: a cambered one's is negative.
    pub idle: Radians,
}

/// The water a strip of foil runs through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    /// How fast it goes by.
    pub speed: MetersPerSecond,
    /// The strip's angle to it.
    pub angle: Radians,
    /// How deep it is.
    pub depth: Meters,
    /// The whole foil's span in the water, and that over its mean chord.
    pub span: Meters,
    /// The span over the mean chord.
    pub aspect: f64,
    /// Whether air has got down to its back.
    pub aired: bool,
}

/// What a strip carries, over `½ ρ V²` and its area.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Carries {
    /// Across the flow.
    pub lift: f64,
    /// Along it.
    pub drag: f64,
    /// Whether it cavitates.
    pub cavitates: bool,
}

/// How far a pressure `under` Pa under the water's is, over `½ ρ V²`.
fn number(under: f64, density: f64, speed: f64) -> f64 {
    under / (0.5 * density * speed * speed).max(1e-6)
}

/// What a plate at `angle` carries square to itself with a cavity `number` all along its back.
fn plate(angle: f64, number: f64) -> f64 {
    let sin = det::sin(angle.abs());
    2.0 * PI * sin / (4.0 + PI * sin) * (1.0 + number)
}

impl Foil {
    /// The `C_L` past which a cavity opens on its back at `run`, by the water's own pressure there.
    #[must_use]
    pub fn cavitates_past(&self, run: &Run, water: &Water) -> f64 {
        let density = water.density.value();
        let over = AIR - VAPOUR + density * water.gravity.value() * run.depth.value().max(0.0);
        let sigma = number(over, density, run.speed.value());
        (4.0 * (det::sqrt(1.0 + sigma) - 1.0 - self.thick)).max(0.0)
    }

    /// What it carries for each radian at `run`, wetted all over: the surface's mirror and its own downwash in it; and that downwash's share.
    fn slope(&self, run: &Run) -> (f64, f64) {
        let deep = run.depth.value().max(0.0) / self.chord.value();
        let mirror = (1.0 + 16.0 * deep * deep) / (2.0 + 16.0 * deep * deep);
        let biplane = 1.0 + 1.0 / (1.0 + 12.0 * run.depth.value().max(0.0) / run.span.value().max(1e-6));
        let downwash = biplane / (PI * run.aspect.max(0.1));
        let section = 2.0 * PI * mirror;
        (section / (1.0 + section * downwash), downwash)
    }

    /// What it carries at `run` in `water`.
    #[must_use]
    pub fn carries(&self, run: &Run, water: &Water) -> Carries {
        let angle = run.angle.value() - self.idle.value();
        let density = water.density.value();
        let way = if angle < 0.0 { -1.0 } else { 1.0 };
        let faces = |under: Pascals| plate(angle, number(under.value(), density, run.speed.value()));
        if run.aired {
            let normal = faces(Pascals::new(density * water.gravity.value() * run.depth.value().max(0.0)));
            let (sin, cos) = det::sin_cos(angle.abs());
            return Carries { lift: way * normal * cos, drag: 0.5 * SKIN + normal * sin, cavitates: false };
        }
        let (slope, downwash) = self.slope(run);
        let wetted = slope * angle.abs();
        let starts = self.cavitates_past(run, water);
        if wetted <= starts {
            return Carries { lift: way * wetted, drag: SKIN + wetted * wetted * downwash, cavitates: false };
        }
        let still = AIR - VAPOUR + density * water.gravity.value() * run.depth.value().max(0.0);
        let lift = faces(Pascals::new(still)).max(starts).min(wetted);
        // As its back goes into vapour it loses the suction at its nose, and its lift leans back with its face.
        let lost = 1.0 - lift / wetted;
        let drag = SKIN * (1.0 - 0.5 * lost) + lost * lift * det::tan(angle.abs()) + lift * lift * downwash;
        Carries { lift: way * lift, drag, cavitates: true }
    }

    /// The spray it throws where it cuts the surface, as a drag's area: `0.24 (t c)²` (Hoerner 1965, ch. 10).
    #[must_use]
    pub fn spray(&self) -> f64 {
        let thick = self.thick * self.chord.value();
        0.24 * thick * thick
    }
}
