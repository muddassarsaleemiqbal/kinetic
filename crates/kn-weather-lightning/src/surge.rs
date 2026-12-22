//! What a stroke does to what it hits (`weather-precip.md` §3.3). Solved here as a quasi-static impulse balance at the
//! moment of the strike, its result handed to the 240 Hz networks, which never see microseconds. A stroke on a line's
//! conductor splits both ways along its surge impedance, V = ½ Z₀ I (IEEE Std 1243). An arrester within reach clamps
//! the line to its residual voltage and absorbs W = V_res Q, surviving if that is within its rated energy and failing
//! short to earth if not (IEC 60099-4); with no working arrester an insulator whose impulse withstand (BIL) is below
//! the surge flashes over. A stroke down an earthed mast raises its foot by I R_earth and its top by L dI/dt more, and
//! flashes back to what it carries when that passes the insulation.
//!
//! A line under an earthed wire ([`Shield`]) takes its strokes on that. The wire's two ways, ½ Z_g, and the pole's down
//! conductor to its rod share the current; the pole's top rises as a mast's does, and the conductors under it by the share C
//! that the wire couples into them, so their insulators stand (1 − C) of the rise (IEEE Std 1243-1997, annex C). What the
//! rods of the poles either side would take off before the crest is left out, so the rise is the highest it can be.

use kn_units::{Henries, Joules, Ohms, Volts};

use crate::earth::{Earth, Rod};
use crate::storm::Stroke;

/// An overhead line where a stroke lands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// Its surge impedance, about 400 Ω for a single conductor.
    pub impedance: Ohms,
    /// Its insulators' basic impulse level, 95 kV on an 11 kV line.
    pub insulation: Volts,
}

/// A metal-oxide surge arrester.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arrester {
    /// Its residual voltage at the stroke's current.
    pub residual: Volts,
    /// The energy it takes without failing.
    pub rated: Joules,
}

/// What a stroke did to a line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LineStrike {
    /// The insulation withstood the surge.
    Withstood {
        /// The surge's voltage.
        surge: Volts,
    },
    /// An arrester clamped the surge and took its energy.
    Clamped {
        /// The energy it absorbed.
        absorbed: Joules,
        /// Whether it survived, or failed short to earth.
        survived: bool,
    },
    /// An insulator flashed over: a fault from the phase to earth.
    Flashover {
        /// The surge's voltage.
        surge: Volts,
    },
}

/// The surge a stroke sends each way along a line of `impedance`: ½ Z₀ I.
#[must_use]
pub fn surge(stroke: &Stroke, impedance: Ohms) -> Volts {
    Volts::new(0.5 * impedance.value() * stroke.peak.value().abs())
}

/// A stroke on `line`, protected by `arrester` if there is a working one within reach.
#[must_use]
pub fn strike_line(stroke: &Stroke, line: &Line, arrester: Option<&Arrester>) -> LineStrike {
    let voltage = surge(stroke, line.impedance);
    if let Some(arrester) = arrester {
        let absorbed = arrester.residual.value() * stroke.charge().value();
        return LineStrike::Clamped { absorbed: Joules::new(absorbed), survived: absorbed <= arrester.rated.value() };
    }
    if voltage.value() > line.insulation.value() {
        LineStrike::Flashover { surge: voltage }
    } else {
        LineStrike::Withstood { surge: voltage }
    }
}

/// What a stroke did at an earthed mast.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundRise {
    /// The rise of the earth at the mast's foot, I R.
    pub foot: Volts,
    /// The rise at its top, the foot's and L dI/dt.
    pub top: Volts,
    /// Whether the top flashed back across the insulation.
    pub backflash: bool,
}

/// A stroke down a mast whose earth is `earth` and whose down conductor is `down`, carrying insulation of
/// `insulation`.
#[must_use]
pub fn ground_rise(stroke: &Stroke, earth: Ohms, down: Henries, insulation: Volts) -> GroundRise {
    let foot = stroke.peak.value().abs() * earth.value();
    let top = foot + down.value() * stroke.steepness();
    GroundRise { foot: Volts::new(foot), top: Volts::new(top), backflash: top > insulation.value() }
}

/// An earthed wire strung over a line, with a rod at every pole.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shield {
    /// The rod at each pole's foot, and the ground it is in.
    pub rod: Rod,
    /// That ground.
    pub earth: Earth,
    /// The down conductor's inductance.
    pub down: Henries,
    /// The wire's surge impedance.
    pub impedance: Ohms,
    /// The share of the wire's voltage that the conductors under it take up, about 0.2 to 0.4.
    pub coupling: f64,
}

impl Shield {
    /// What a stroke on the wire puts across the insulators under it.
    #[must_use]
    pub fn across(&self, stroke: &Stroke) -> Volts {
        let ways = 0.5 * self.impedance.value();
        let foot = self.rod.struck(self.earth, stroke.peak);
        let share = ways / (ways + foot.value());
        let rise = ground_rise(stroke, foot, self.down, Volts::ZERO).top.value();
        Volts::new((1.0 - self.coupling) * share * rise)
    }

    /// A stroke on the wire over `line`. One that passes its insulation flashes back to the conductors, unless an arrester
    /// there clamps it: that takes only the charge the pole drives on into them, against the ½ Z₀ of their two ways.
    #[must_use]
    pub fn strike(&self, stroke: &Stroke, line: &Line, arrester: Option<&Arrester>) -> LineStrike {
        let surge = self.across(stroke);
        if surge.value() <= line.insulation.value() {
            return LineStrike::Withstood { surge };
        }
        let Some(arrester) = arrester else { return LineStrike::Flashover { surge } };
        let into = (surge.value() - arrester.residual.value()) / (0.5 * line.impedance.value());
        let share = (into / stroke.peak.value().abs()).clamp(0.0, 1.0);
        let absorbed = arrester.residual.value() * stroke.charge().value() * share;
        LineStrike::Clamped { absorbed: Joules::new(absorbed), survived: absorbed <= arrester.rated.value() }
    }
}

#[cfg(test)]
mod tests;
