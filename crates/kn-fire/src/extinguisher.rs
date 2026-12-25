//! A powder extinguisher: a cylinder of dry powder under nitrogen, emptied through a hose in some fifteen seconds.
//!
//! - **How hard it sprays** falls as its gas's pressure over the air's does while the powder leaves it room: `ṁ ∝ √(p − p₀)`, `p V` kept (the gas has no time to be warmed, and little to be
//!   cooled, in a jet that is nearly all powder).
//! - **How large a fire it puts out** goes by its rate. EN 3-7 rates a 6 kg one 233B: a trained hand puts out 233 litres of burning heptane, a tray of 7.32 m². So a square metre
//!   takes some 60 g a second, and a small extinguisher on a large fire puts out nothing.
//! - **Out of gas**, by a slow leak at its valve over the years, it sprays nothing, full of powder as it is: what the gauge on it is for.

use kn_math::det;
use kn_units::{Kilograms, Pascals, Seconds, SquareMeters};

/// The air's pressure, Pa.
const AIR: f64 = 101_325.0;
/// Dry powder's bulk density, kg/m³.
const POWDER: f64 = 900.0;
/// The rate that puts out a square metre of burning liquid, kg/(m²·s): 6 kg in 13.5 s over 7.32 m² (EN 3-7's 233B).
const PUTS_OUT: f64 = 0.0607;
/// What it sprays a second at its full pressure, for each kilogram of its charge, so that it is empty in 15 s, 1/s.
const JET: f64 = 0.1;
/// How much of its powder never leaves it (EN 3-7 allows a tenth).
const STAYS: f64 = 0.05;
/// The gauge pressure under which its hose passes no steady jet, Pa.
const SPUTTERS: f64 = 1.5e5;
/// What is lost of a sound one's pressure a year (an estimate: it stays in the gauge's green for ten).
const LEAKS: f64 = 0.02;
const YEAR: f64 = 365.25 * 86_400.0;

/// A powder extinguisher.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Extinguisher {
    /// Its powder when full, kg.
    pub charge: Kilograms,
    /// What it sprays a second at its full pressure, kg.
    jet: f64,
    /// The room over the powder when full, m³, and the nitrogen in it as `p V`, J.
    room: f64,
    gas: f64,
    left: f64,
}

impl Extinguisher {
    /// A 6 kg one of EN 3-7's usual sizes: 15 bar, a cylinder of 9 litres, empty in 15 s.
    #[must_use]
    pub fn powder() -> Self {
        Self::of(Kilograms::new(6.0))
    }

    /// One of `charge` kg in the same proportions, as long in emptying.
    #[must_use]
    pub fn of(charge: Kilograms) -> Self {
        let m = charge.value();
        let room = m * (9e-3 / 6.0 - 1.0 / POWDER);
        Self { charge, jet: m * JET, room, gas: (15e5 + AIR) * room, left: m }
    }

    /// The pressure its gauge shows, over the air's.
    #[must_use]
    pub fn gauge(&self) -> Pascals {
        Pascals::new(self.gas / self.over() - AIR)
    }

    /// The room its gas has over the powder now, m³.
    fn over(&self) -> f64 {
        self.room + (self.charge.value() - self.left) / POWDER
    }

    /// The powder still in it.
    #[must_use]
    pub const fn left(&self) -> Kilograms {
        Kilograms::new(self.left)
    }

    /// Sprays for `dt`; how large a burning pool that puts out, nothing once it is empty or flat.
    pub fn spray(&mut self, dt: Seconds) -> SquareMeters {
        let pressure = self.gauge().value();
        let most = (self.left - STAYS * self.charge.value()).max(0.0);
        if pressure < SPUTTERS || most <= 0.0 {
            return SquareMeters::new(0.0);
        }
        let rate = self.jet * det::sqrt(pressure / 15e5);
        self.left -= (rate * dt.value()).min(most);
        SquareMeters::new(rate / PUTS_OUT)
    }

    /// Hangs on its wall for `time`, its valve `worse` times as leaky as a sound one.
    pub fn hang(&mut self, time: Seconds, worse: f64) {
        // Down to the air's pressure and no further.
        let empty = AIR * self.over();
        self.gas = empty + (self.gas - empty) * det::exp(-LEAKS * worse * time.value() / YEAR);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 6 kg are gone in 15 s, its gauge down from 15 bar to 3½; it starts able to put out 9 m² and ends at 5, so 233B's 7.3 are out within the first
    /// half. One with a bad valve is flat in ten years.
    #[test]
    fn a_bottle_of_powder_lasts_a_quarter_of_a_minute() {
        let mut one = Extinguisher::powder();
        let dt = Seconds::new(0.01);
        let first = one.spray(dt).value();
        let (mut last, mut steps) = (first, 1);
        loop {
            let area = one.spray(dt).value();
            if area <= 0.0 {
                break;
            }
            (last, steps) = (area, steps + 1);
        }
        let (time, gauge) = (f64::from(steps) * 0.01, one.gauge().value() / 1e5);
        println!("{first} m2, {last} m2, {time} s, {gauge} bar");
        assert!((14.0..16.0).contains(&time) && (3.0..4.0).contains(&gauge));
        assert!(first > 7.32 && first < 10.0 && last > 4.5);
        assert!((one.left().value() - 0.3).abs() < 1e-9);
        let mut old = Extinguisher::powder();
        old.hang(Seconds::new(10.0 * YEAR), 1.0);
        assert!(old.gauge().value() > 12e5);
        old.hang(Seconds::new(10.0 * YEAR), 12.0);
        assert!(old.spray(dt).value() <= 0.0 && old.left().value() > 5.9);
    }
}
