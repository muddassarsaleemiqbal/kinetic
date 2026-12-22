//! Silt round a spool: oil leaking past a spool that stands still under pressure carries fines into the gap and leaves them there, until it
//! takes more to move the spool than its solenoid or its spring has.
//!
//! It grows with the pressure over the lands, the dirt in the oil and the time it stands (Moog, *Contamination and servovalves*, technical
//! paper: a spool held in one place under high pressure locks within 5 to 10 minutes, and a common solenoid or return spring no longer
//! moves it after 3 to 5, in oil such as machines have). Set by that: 50 N, a solenoid's or a spring's, after 4 minutes at 210 bar in dirty
//! oil, ISO 4406 21/18, some 20 mg/L. In oil at 18/16/13 the same takes two hours. One move wipes it out.

use kn_math::det;
use kn_units::{Newtons, Pascals, Seconds};

use crate::Dirt;

/// Newtons for each kg/m³ of dirt, Pa of pressure and second standing.
const PACKS: f64 = 50.0 / (0.020 * 2.1e7 * 240.0);
/// The most it holds with, N: the gap is full.
const FULL: f64 = 250.0;

/// The silt round one spool.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Silt {
    holds: f64,
}

impl Silt {
    /// The spool stands for `time` under `pressure` in oil with `dirt` in it.
    pub fn stand(&mut self, dirt: &Dirt, pressure: Pascals, time: Seconds) {
        let packed = PACKS * dirt.held().value() * det::max(pressure.value(), 0.0) * det::max(time.value(), 0.0);
        self.holds = det::min(self.holds + packed, FULL);
    }

    /// What it holds the spool with.
    #[must_use]
    pub const fn holds(&self) -> Newtons {
        Newtons::new(self.holds)
    }

    /// Pushes the spool with `force`: whether it moves, and is free again.
    pub fn push(&mut self, force: Newtons) -> bool {
        let moves = force.value().abs() > self.holds;
        if moves {
            self.holds = 0.0;
        }
        moves
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_spool_left_in_dirty_oil_sticks() {
        let minutes = |dirt: Dirt| {
            let mut s = Silt::default();
            let mut t = 0.0;
            while s.holds().value() < 50.0 {
                s.stand(&dirt, Pascals::from_bar(210.0), Seconds::new(1.0));
                t += 1.0 / 60.0;
            }
            assert!(!s.push(Newtons::new(45.0)) && s.push(Newtons::new(-60.0)) && s.holds().value() < 1e-12);
            t
        };
        let mut dirty = Dirt::CLEAN;
        dirty.stir(kn_units::Kilograms::new(0.0193e-3), kn_units::CubicMeters::new(1e-3));
        assert!((3.0..5.0).contains(&minutes(dirty)), "{}", minutes(dirty));
        assert!((90.0..150.0).contains(&minutes(Dirt::CLEAN)), "{}", minutes(Dirt::CLEAN));
    }
}
