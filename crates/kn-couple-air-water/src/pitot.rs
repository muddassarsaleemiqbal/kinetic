//! A pitot tube and its static port, and what an airspeed indicator and an altimeter on their lines read
//! (`docs/design/air-water-aero.md` §2.6).
//!
//! - **Clear:** the tube's line stands at the air's total pressure, `p (1 + 0.2 M²)^3.5`, and the port's at the static
//!   pressure. The indicator turns their difference into sea level's speed for it, `V = a₀ √(5 ((q/p₀ + 1)^{2/7} − 1))` (both
//!   isentropic flow; Anderson, *Fundamentals of Aerodynamics*, ch. 8).
//! - **Iced:** ice grows on the tube's lip as on any leading edge ([`Ice`]) and closes its mouth once it is as thick as the
//!   mouth is wide. Then the drain hole lets the line down to the static pressure and the indicator falls to nothing;
//!   with the drain shut too, the line keeps the pressure it had, and the indicator reads height: it rises in a climb.
//! - **A blocked port** keeps its own pressure, for the altimeter too, which then stays at one height.
//! - **Its heater** melts ice off the lip by its power's share that reaches it over the ice's heat of fusion.

use kn_aero_surface::{Ice, LeadingEdge};
use kn_atmo::AtmoSample;
use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Pascals, Seconds, Watts};

use crate::icing;

/// Sea level's standard pressure and speed of sound (ISO 2533), which an indicator is made to.
const SEA: (f64, f64) = (101_325.0, 340.294);
/// How long the lines take to follow, s: open, and through the drain hole alone (estimates).
const LAG: (f64, f64) = (0.1, 2.0);
/// The share of the heater's power that reaches the lip (an estimate).
const REACHES: f64 = 0.3;
/// The heat a cubic metre of glaze takes to melt, J/m³ (917 kg/m³ × 334 kJ/kg).
const MELTS: f64 = 306.3e6;

/// A pitot tube, its static port and the lines to them.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pitot {
    /// The tube's outer diameter and its mouth's.
    pub tube: (Meters, Meters),
    /// Its heater's power when it is on.
    pub heater: Watts,
    /// The ice on its lip.
    pub ice: Ice,
    /// Whether its drain hole is blocked, and its static port.
    pub blocked: (bool, bool),
    /// The pressure in the tube's line and the port's.
    line: (Pascals, Pascals),
}

impl Pitot {
    /// A clean tube of these outer and mouth diameters with a heater of `heater`, standing in air at `pressure`.
    #[must_use]
    pub fn new(tube: (Meters, Meters), heater: Watts, pressure: Pascals) -> Self {
        Self { tube, heater, ice: Ice::default(), blocked: (false, false), line: (pressure, pressure) }
    }

    /// Whether ice has closed its mouth.
    #[must_use]
    pub fn is_iced(&self) -> bool {
        self.ice.thickness >= self.tube.1
    }

    /// `dt` in the air `sample` found, which meets the tube at `speed`, its heater on or off.
    pub fn step(&mut self, sample: &AtmoSample, speed: MetersPerSecond, heated: bool, dt: Seconds) {
        let (outer, p) = (self.tube.0.value(), sample.pressure.value());
        let mach = det::max(speed.value(), 0.0) / sample.speed_of_sound.value().max(1.0);
        let face = core::f64::consts::FRAC_PI_4 * outer * outer;
        let melted = if heated { REACHES * self.heater.value() / (MELTS * face.max(1e-9)) } else { 0.0 };
        let edge = LeadingEdge { radius: Meters::new(0.5 * outer), height: Meters::new(outer) };
        self.ice.grow(&icing(sample), edge, speed, mach, MetersPerSecond::new(melted), dt);
        let total = p * det::pow(1.0 + 0.2 * mach * mach, 3.5);
        let follow =
            |line: Pascals, to: f64, lag: f64| Pascals::new(to + (line.value() - to) * det::exp(-dt.value() / lag));
        if !self.is_iced() {
            self.line.0 = follow(self.line.0, total, LAG.0);
        } else if !self.blocked.0 {
            self.line.0 = follow(self.line.0, p, LAG.1);
        }
        if !self.blocked.1 {
            self.line.1 = follow(self.line.1, p, LAG.0);
        }
    }

    /// What an airspeed indicator on its lines reads.
    #[must_use]
    pub fn airspeed(&self) -> MetersPerSecond {
        let q = det::max((self.line.0 - self.line.1).value(), 0.0);
        MetersPerSecond::new(SEA.1 * det::sqrt(5.0 * (det::pow(q / SEA.0 + 1.0, 2.0 / 7.0) - 1.0)))
    }

    /// What an altimeter on its static line reads, set to the standard pressure: ISO 2533's troposphere turned round.
    #[must_use]
    pub fn height(&self) -> Meters {
        Meters::new(288.15 / 0.0065 * (1.0 - det::pow(self.line.1.value().max(1.0) / SEA.0, 0.190_263)))
    }
}

#[cfg(test)]
mod tests;
