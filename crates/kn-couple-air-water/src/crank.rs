//! What a propeller's blow does to the engine behind it (`docs/catalogue/aero.md`, `piston_aero_engine`): a sudden stoppage.
//!
//! The blow takes `δ` off the propeller's speed at once and leaves the crank and what turns with it running on. The nose of the crank
//! between them is a spring in torsion, `k = G J / L`, so the two swing against each other and it is twisted to
//!
//! `T = δ √(k I)`, `1/I = 1/I_propeller + 1/I_crank`
//!
//! (two flywheels on a shaft, one set moving: Den Hartog, *Mechanical Vibrations*, 4th ed., 1956, §2.4). It parts where `16 T / π d³`
//! passes its steel's shear strength. Whatever is left of its life after a lesser blow this does not say.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Pascals, RadiansPerSecond};

/// The nose of an engine's crank, from its propeller's flange to its first throw, and what turns on either end of it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CrankNose {
    /// Its diameter.
    pub diameter: Meters,
    /// Its length.
    pub length: Meters,
    /// Its steel's shear modulus.
    pub rigidity: Pascals,
    /// The shear stress it parts at.
    pub strength: Pascals,
    /// The propeller on its flange.
    pub propeller: KilogramMetersSquared,
    /// The crank and what turns with it.
    pub crank: KilogramMetersSquared,
}

impl CrankNose {
    /// How far a blow that takes `lost` off the propeller's speed at once twists it.
    #[must_use]
    pub fn jolted(&self, lost: RadiansPerSecond) -> NewtonMeters {
        let (d, propeller, crank) = (self.diameter.value(), self.propeller.value(), self.crank.value());
        let stiff = self.rigidity.value() * PI * d * d * d * d / (32.0 * self.length.value());
        let both = propeller * crank / (propeller + crank);
        NewtonMeters::new(lost.value().abs() * det::sqrt(stiff * both))
    }

    /// The torque it parts at.
    #[must_use]
    pub fn parts_at(&self) -> NewtonMeters {
        let d = self.diameter.value();
        NewtonMeters::new(self.strength.value() * PI * d * d * d / 16.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 60 mm nose 0.3 m long between a propeller of 2 kg·m² and a crank of 1: by hand 339.3 kN·m/rad of spring, 475.6 N·m for each rad/s
    /// lost at once, and 33.9 kN·m to part at 800 MPa; so a propeller that loses 71 rad/s (680 rpm) at once breaks it. Two flywheels stepped
    /// by hand on that spring come to the same twist.
    #[test]
    fn a_sudden_stoppage_twists_the_crank_as_two_flywheels_on_a_shaft() {
        let nose = CrankNose {
            diameter: Meters::new(0.06),
            length: Meters::new(0.3),
            rigidity: Pascals::new(8.0e10),
            strength: Pascals::new(8.0e8),
            propeller: KilogramMetersSquared::new(2.0),
            crank: KilogramMetersSquared::new(1.0),
        };
        let one = nose.jolted(RadiansPerSecond::new(1.0)).value();
        assert!((one - 475.6).abs() < 0.5, "{one}");
        assert!((nose.parts_at().value() - 33_929.0).abs() < 5.0, "{:?}", nose.parts_at());
        assert!((nose.parts_at().value() / one - 71.3).abs() < 0.2);
        let (spring, dt) = (339_292.0, 1.0e-7);
        let (mut twist, mut rates, mut most) = (0.0_f64, [-1.0, 0.0], 0.0_f64);
        for _ in 0..50_000 {
            let torque = spring * twist;
            rates = [rates[0] + torque / 2.0 * dt, rates[1] - torque * dt];
            twist += (rates[1] - rates[0]) * dt;
            most = most.max(spring * twist);
        }
        assert!((most / one - 1.0).abs() < 1.0e-3, "{most} against {one}");
    }
}
