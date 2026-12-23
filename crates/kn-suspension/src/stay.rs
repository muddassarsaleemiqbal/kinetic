//! Gas struts, that hold a bonnet, a tailgate or a cab's window up (`docs/catalogue/body.md`, `gas_strut_stay`): a rod that nitrogen pushes out of its tube.
//!
//! The gas is on both sides of the piston, joined through a hole in it, so what it pushes on is the rod's own section alone:
//!
//! ```text
//! p (V₀ − A x) = n R T          F = (p − p₀) A
//! ```
//!
//! - **It weakens in the cold** as its gas does, 3.4 % for every 10 K (makers say 3.3), and with it whatever it held stays up no longer.
//! - **It pushes harder pushed in**, by the rod's volume in the tube's: 30 to 40 % over the whole stroke for a rod of 8 mm in a tube of 18 (ACE, *Industrial gas springs*,
//!   GS-19: 24 to 35 %).
//! - **It moves slowly.** The gas goes through the hole as the square of its speed, and over the last centimetres out the piston runs in the oil at the tube's end.
//! - **It ages.** Nitrogen creeps through its seal year by year, faster the warmer, and each metre its rod runs wears that: ACE give 10,000 m. How fast it leaks is an **estimate**,
//!   a twentieth of its gas a year and as much again at the end of its travel's life.
//! - **It sticks.** Its seal rubs, more in the cold, and more to break away once it has stood: that keeps up a lid that its gas no longer quite carries, until somebody touches it.

use core::f64::consts::PI;

use kn_units::{Kelvin, Meters, MetersPerSecond, Newtons, Seconds};

use crate::Push;

/// The air outside, Pa, and the warmth its force is given at, K.
const AIR: f64 = 101_325.0;
const ROOM: f64 = 293.15;
/// How much faster its gas creeps out for each kelvin, 1/K: twice as fast for 13 K, as gases go through rubber (an estimate of the class).
const WARMS: f64 = 0.055;
/// The share of its gas it loses in a year at room warmth, new, and over how many metres of travel that doubles.
const LEAKS: f64 = 0.05;
const LASTS: f64 = 10_000.0;
const YEAR: f64 = 31_557_600.0;
/// What its seal rubs, a share of its force, and by how much more for each kelvin under room warmth; and how much more it takes to move it once it has stood (estimates).
const RUBS: f64 = 0.06;
const STIFFENS: f64 = 0.005;
const BREAKS: f64 = 1.3;
/// The speed under which its seal creeps and does not slide yet, m/s.
const CREEPS: f64 = 0.002;
/// The force over balance that has it go at a quarter of a metre a second, a share of its own, and how many times as hard the oil brakes it over the last of its way out, m.
const FLOWS: f64 = 0.8;
const OILED: (f64, f64) = (0.03, 12.0);

/// A gas strut.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stay {
    /// Its length all the way out, between its ball sockets.
    pub long: Meters,
    /// How far it goes in.
    pub stroke: Meters,
    /// Its rod's diameter.
    pub rod: Meters,
    /// Its tube's bore.
    pub bore: Meters,
    /// What it pushes with all the way out at 20 °C, new.
    pub force: Newtons,
    /// The share of its gas it still has.
    pub left: f64,
    /// How far its rod has run in all.
    pub ran: Meters,
}

impl Stay {
    /// A new one of `force` and `stroke`, as makers build them with an 8 mm rod: twice its stroke and 50 mm long.
    #[must_use]
    pub const fn new(force: Newtons, stroke: Meters) -> Self {
        Self {
            long: Meters::new(2.0 * stroke.value() + 0.05),
            stroke,
            rod: Meters::new(0.008),
            bore: Meters::new(0.0165),
            force,
            left: 1.0,
            ran: Meters::new(0.0),
        }
    }

    /// What its gas pushes with `squeezed` in at `warm`, and by how much more each metre further in.
    #[must_use]
    pub fn gas(&self, squeezed: Meters, warm: Kelvin) -> (Newtons, f64) {
        let area = 0.25 * PI * self.rod.value() * self.rod.value();
        // The tube's room with the rod out; the oil and the piston take a tenth of it.
        let room = 0.9 * 0.25 * PI * self.bore.value() * self.bore.value() * (self.stroke.value() + 0.02);
        let took = area * squeezed.value().clamp(0.0, self.stroke.value());
        let filled = AIR + self.force.value() / area;
        let pressure = filled * self.left * warm.value() / ROOM * room / (room - took).max(0.1 * room);
        (Newtons::new(((pressure - AIR) * area).max(0.0)), pressure * area * area / (room - took).max(0.1 * room))
    }

    /// What its seal rubs at `warm`, sliding.
    #[must_use]
    pub fn rubs(&self, warm: Kelvin) -> Newtons {
        let cold = (ROOM - warm.value()).max(0.0);
        Newtons::new(RUBS * self.force.value() * (1.0 + STIFFENS * cold))
    }

    /// What its seal holds at `warm` once it has stood.
    #[must_use]
    pub fn grips(&self, warm: Kelvin) -> Newtons {
        Newtons::new(BREAKS * self.rubs(warm).value())
    }

    /// Its push at `length` between its sockets, closing at `closing`, at `warm`: the gas's, less or more what its seal rubs and its hole and oil hold back.
    #[must_use]
    pub fn push(&self, length: Meters, closing: MetersPerSecond, warm: Kelvin) -> Push {
        let squeezed = self.long.value() - length.value();
        let v = closing.value();
        let (gas, stiffness) = self.gas(Meters::new(squeezed), warm);
        let slow = v.abs() < CREEPS;
        let grip = self.rubs(warm).value();
        let rubs = if slow { grip * v / CREEPS } else { grip.copysign(v) };
        // Out at the end of its way the oil brakes it, not in.
        let oiled = if v < 0.0 && squeezed < OILED.0 { OILED.1 } else { 1.0 };
        let hole = oiled * FLOWS * self.force.value() / (0.25 * 0.25);
        let damping = 2.0 * hole * v.abs() + if slow { grip / CREEPS } else { 0.0 };
        Push { force: gas.value() + rubs + hole * v * v.abs(), stiffness, damping }
    }

    /// Its rod runs `way` more, in or out.
    pub fn runs(&mut self, way: Meters) {
        self.ran += Meters::new(way.value().abs());
    }

    /// `time` goes by at `warm`: some of its gas has crept out.
    pub fn ages(&mut self, time: Seconds, warm: Kelvin) {
        let worn = 1.0 + self.ran.value() / LASTS;
        let rate = LEAKS / YEAR * worn * libm::exp(WARMS * (warm.value() - ROOM));
        self.left *= libm::exp(-rate * time.value());
    }
}

#[cfg(test)]
mod tests;
