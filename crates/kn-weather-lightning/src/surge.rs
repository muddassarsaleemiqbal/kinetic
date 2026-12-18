//! What a stroke does to what it hits (`weather-precip.md` §3.3). Solved here as a quasi-static impulse balance at the
//! moment of the strike, its result handed to the 240 Hz networks, which never see microseconds. A stroke on a line's
//! conductor splits both ways along its surge impedance, V = ½ Z₀ I (IEEE Std 1243). An arrester within reach clamps
//! the line to its residual voltage and absorbs W = V_res Q, surviving if that is within its rated energy and failing
//! short to earth if not (IEC 60099-4); with no working arrester an insulator whose impulse withstand (BIL) is below
//! the surge flashes over. A stroke down an earthed mast raises its foot by I R_earth and its top by L dI/dt more, and
//! flashes back to what it carries when that passes the insulation.

use kn_units::{Henries, Joules, Ohms, Volts};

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

#[cfg(test)]
mod tests;
