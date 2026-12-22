//! Bump stops of foamed (microcellular) polyurethane.
//!
//! A foam squeezed bends its cells' walls, and then has only the gas in them left to squeeze: `σ = E ε + p₀ ε / (1 − ε − φ)`,
//! `φ` the share of it that is solid, by Boyle's law for gas kept in cells that do not spread. So a stop starts soft, and
//! stiffens without limit as it closes on its own solid. It gives back less than it took.

use kn_units::{Meters, MetersPerSecond, NewtonsPerMeter, Pascals, SquareMeters};

use crate::Push;

/// The solid's density, kg/m³ (cast polyurethane), and the air's pressure in its cells.
const SOLID: f64 = 1_150.0;
const AIR: f64 = 101_325.0;
/// The share of its push it loses to its own damping, at the rate it is struck at: an estimate for a foamed rubber.
const LOSS: f64 = 0.2;
/// The rate a stop is struck at, 1/s, that its loss is taken at: about a wheel's hop.
const STRUCK: f64 = 60.0;

/// A bump stop.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stop {
    /// Its section.
    pub area: SquareMeters,
    /// Its height with nothing on it.
    pub height: Meters,
    /// Its foam's density over its solid's.
    pub dense: f64,
    /// Its own stiffness as its cells bend.
    pub modulus: Pascals,
}

impl Stop {
    /// One of `height` and `area` in foam of 500 kg/m³, whose cells' walls give at 2 MPa: an estimate for a spring aid.
    #[must_use]
    pub fn foam(area: SquareMeters, height: Meters) -> Self {
        Self { area, height, dense: 500.0 / SOLID, modulus: Pascals::new(2e6) }
    }

    /// Its push squeezed by `squeezed`, closing at `closing`.
    #[must_use]
    pub fn push(&self, squeezed: Meters, closing: MetersPerSecond) -> Push {
        let strain = squeezed.value() / self.height.value();
        if strain <= 0.0 {
            return Push::default();
        }
        // Past where its gas has a fiftieth of its room left it is its solid.
        let room = 1.0 - self.dense;
        let near = 0.98 * room;
        let e = strain.min(near);
        let (area, height) = (self.area.value(), self.height.value());
        let slope = self.modulus.value() + AIR * room / ((room - e) * (room - e));
        let stress = self.modulus.value() * e + AIR * e / (room - e) + slope * (strain - e);
        let stiffness = slope * area / height;
        let damping = LOSS * stiffness / STRUCK;
        // It pushes and never pulls: opened faster than it grows back, it is left behind.
        let force = stress * area + damping * closing.value();
        if force > 0.0 { Push { force, stiffness, damping } } else { Push::default() }
    }

    /// Its rate as it is first touched.
    #[must_use]
    pub fn first(&self) -> NewtonsPerMeter {
        NewtonsPerMeter::new(self.push(Meters::new(1e-9), MetersPerSecond::new(0.0)).stiffness)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_stop_starts_soft_and_closes_hard() {
        let s = Stop::foam(SquareMeters::new(2e-3), Meters::new(0.06));
        let still = MetersPerSecond::new(0.0);
        let push = |mm: f64| s.push(Meters::new(mm * 1e-3), still);
        // By hand at half its height: 2 MPa × 0.5 + 0.1013 × 0.5 / (0.5652 − 0.5) = 1.777 MPa on 20 cm², 3.55 kN.
        assert!((push(30.0).force - 3_554.0).abs() < 10.0, "{}", push(30.0).force);
        assert!((s.first().value() - (2e6 + 101_325.0 / 0.565_2) * 2e-3 / 0.06).abs() < 50.0);
        assert!(push(33.0).stiffness > 20.0 * push(3.0).stiffness);
        // Its push and its rate run on without a step.
        for mm in [5.0, 20.0, 33.2, 40.0] {
            let slope = (push(mm + 1e-3).force - push(mm - 1e-3).force) / 2e-6;
            assert!((slope / push(mm).stiffness - 1.0).abs() < 1e-2, "{mm}");
        }
        assert!(s.push(Meters::new(-0.01), still) == Push::default());
        assert!(s.push(Meters::new(0.02), MetersPerSecond::new(-10.0)).force >= 0.0);
    }
}
