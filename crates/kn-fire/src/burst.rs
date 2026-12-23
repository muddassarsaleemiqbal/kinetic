//! An air receiver or a gas bottle that bursts (`docs/catalogue/energy-storage.md`, `pressure_vessel`).
//!
//! - **What it holds.** A thin shell parts where its wall has flowed right through, at Barlow's `2 R_m t / D` for its thinnest place
//!   `t`: some four to five times what a new one is worked at. The water that a receiver nobody drains keeps in its
//!   bottom rusts it there from inside, where it isn't seen.
//! - **What it lets go of.** The gas's work as it swells to the air's pressure with no time to lose any heat,
//!   `E = p V / (γ − 1) (1 − (p₀/p)^((γ−1)/γ))`, `p` absolute (Baker and others, *Explosion Hazards and Evaluation*, Elsevier, 1983, ch. 2).
//! - **The blast.** That of as much TNT as gives the same energy, 4.6 MJ/kg, by Kinney and Graham's curve (*Explosive Shocks in
//!   Air*, 2nd ed., Springer, 1985, eq. for a chemical explosion's peak overpressure). Near a vessel it says too much, since its air starts at the
//!   vessel's pressure and no more: it is held to that.
//! - **The end it throws.** A fifth of the energy goes into the shell's flight (Baum's fraction, as the CCPS's *Guidelines for Vapor
//!   Cloud Explosion, Pressure Vessel Burst, BLEVE and Flash Fire Hazards*, 2nd ed., 2010, give it).

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{CubicMeters, Joules, Kilograms, Meters, MetersPerSecond, Pascals};

/// The air's pressure, Pa, its ratio of specific heats, and steel's density, kg/m³.
const AIR: f64 = 101_325.0;
const GAMMA: f64 = 1.4;
const STEEL: f64 = 7_850.0;
/// TNT's energy, J/kg.
const TNT: f64 = 4.6e6;
/// The share of the energy that throws the shell.
const THROWN: f64 = 0.2;

/// Where half of the eardrums break, where the first do, and where windows do, Pa (Eisenberg's probit, as the CCPS gives it; NFPA 921,
/// table 23.13.3.1: 0.5 to 1 psi for glass).
pub const EARDRUMS: f64 = 44e3;
/// See [`EARDRUMS`].
pub const FIRST_EARDRUM: f64 = 16.5e3;
/// See [`EARDRUMS`].
pub const WINDOWS: f64 = 5e3;

/// A round shell with domed ends.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shell {
    /// Its outside diameter.
    pub diameter: Meters,
    /// Its wall as made.
    pub wall: Meters,
    /// What it holds.
    pub volume: CubicMeters,
    /// Its steel's tensile strength.
    pub strength: Pascals,
    /// How much of the wall is gone at the thinnest place.
    pub lost: Meters,
}

/// What a burst did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Burst {
    /// The gauge pressure it burst at.
    pub pressure: Pascals,
    /// What it let go of.
    pub energy: Joules,
    /// How fast its shell flies.
    pub thrown: MetersPerSecond,
}

impl Shell {
    /// The gauge pressure it parts at.
    #[must_use]
    pub fn holds(&self) -> Pascals {
        self.strength * (2.0 * (self.wall - self.lost).value().max(0.0) / self.diameter.value())
    }

    /// What it weighs: a cylinder of its diameter that holds its volume, and two flat ends.
    #[must_use]
    pub fn mass(&self) -> Kilograms {
        let (d, t) = (self.diameter.value(), self.wall.value());
        let section = 0.25 * PI * d * d;
        Kilograms::new(STEEL * t * (PI * d * self.volume.value() / section + 2.0 * section))
    }

    /// What it does with gas at the gauge `pressure` in it: nothing while its wall holds that.
    #[must_use]
    pub fn bursts(&self, pressure: Pascals) -> Option<Burst> {
        if pressure.value() < self.holds().value() || pressure.value() <= 0.0 {
            return None;
        }
        let p = pressure.value() + AIR;
        let fall = 1.0 - det::pow(AIR / p, (GAMMA - 1.0) / GAMMA);
        let energy = p * self.volume.value() / (GAMMA - 1.0) * fall;
        let thrown = det::sqrt(2.0 * THROWN * energy / self.mass().value());
        Some(Burst { pressure, energy: Joules::new(energy), thrown: MetersPerSecond::new(thrown) })
    }
}

impl Burst {
    /// The pressure its blast stands over the air's `away` from it.
    #[must_use]
    pub fn blast(&self, away: Meters) -> Pascals {
        let z = away.value().max(1e-3) / det::pow(self.energy.value() / TNT, 1.0 / 3.0);
        let square = |x: f64| x * x;
        let root = |by: f64| det::sqrt(1.0 + square(z / by));
        let peak = AIR * 808.0 * (1.0 + square(z / 4.5)) / (root(0.048) * root(0.32) * root(1.35));
        Pascals::new(peak.min(self.pressure.value()))
    }

    /// How far off its blast is down to `least`.
    #[must_use]
    pub fn reaches(&self, least: Pascals) -> Meters {
        let (mut near, mut far) = (0.0, 1e4);
        for _ in 0..50 {
            let middle = 0.5 * (near + far);
            if self.blast(Meters::new(middle)).value() > least.value() { near = middle } else { far = middle }
        }
        Meters::new(near)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 270 l of 500 mm in 3 mm of steel, S235's 360 MPa.
    fn workshop() -> Shell {
        Shell {
            diameter: Meters::new(0.5),
            wall: Meters::new(3e-3),
            volume: CubicMeters::new(0.27),
            strength: Pascals::new(360e6),
            lost: Meters::new(0.0),
        }
    }

    #[test]
    fn a_receiver_bursts_far_over_its_pressure_until_it_has_rusted() {
        let mut s = workshop();
        // 2 × 360 MPa × 3 / 500 = 43.2 bar, four times its 11.
        assert!((s.holds().value() - 43.2e5).abs() < 1.0 && s.bursts(Pascals::new(11e5)).is_none());
        s.lost = Meters::new(2.3e-3);
        let b = s.bursts(Pascals::new(11e5)).unwrap();
        // 12.01 bar × 0.27 / 0.4 × (1 − (1.013/12.01)^(2/7)) = 811 kJ × 0.507 = 411 kJ, 89 g of TNT.
        assert!((b.energy.value() / 411e3 - 1.0).abs() < 0.01, "{}", b.energy.value());
        // π 0.5 × 1.375 + 2 × 0.196 = 2.55 m² of 3 mm: 60 kg, thrown at √(2 × 82 kJ / 60 kg) = 52 m/s.
        assert!((s.mass().value() - 60.1).abs() < 0.5 && (b.thrown.value() - 52.3).abs() < 0.5);
    }

    #[test]
    fn a_blast_falls_off_as_kinney_and_grahams() {
        let b = Burst { pressure: Pascals::new(1e9), energy: Joules::new(TNT), thrown: MetersPerSecond::new(0.0) };
        // 1 kg of TNT: by hand at 10 m, 808 × 5.938 / (208.3 × 31.27 × 7.474) = 0.0986 of the air's pressure, 10.0 kPa.
        let at = |r: f64| b.blast(Meters::new(r)).value();
        assert!((at(10.0) / 9.99e3 - 1.0).abs() < 0.01, "{}", at(10.0));
        assert!(at(2.0) > 100e3 && at(100.0) < 1e3);
        let far = b.reaches(Pascals::new(at(10.0)));
        assert!((far.value() - 10.0).abs() < 1e-6);
    }
}
