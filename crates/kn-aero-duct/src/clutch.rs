//! A viscous fan clutch: silicone fluid sheared between the driven plate and the fan's housing, torque
//! `c (ω_in − ω_fan)` (Couette shear, `c = μ A r² / h`; White, *Fluid Mechanics*, 8th ed., 2016, §1.9). A bimetal
//! spring warmed by the air leaving the radiator opens a valve that fills the working chamber, raising `c` tenfold
//! across its band (75 to 90 °C by default, `air-water-aero.md` §5.1), smoothly (a smoothstep). Below the band the
//! fan barely turns at speed; above it the fan is nearly locked to its pulley.
//!
//! The torque is linear in the slip, so the caller can apply it implicitly as a damper between the two shafts.

use kn_units::{Kelvin, NewtonMeterSecondsPerRadian, NewtonMeters, RadiansPerSecond};

/// A viscous fan clutch.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ViscousClutch {
    /// Its drag coefficient with the chamber drained (cold).
    pub cold: NewtonMeterSecondsPerRadian,
    /// How many times that it drags once engaged.
    pub ratio: f64,
    /// The air temperature at which it starts to engage.
    pub engage: Kelvin,
    /// The air temperature at which it is fully engaged.
    pub locked: Kelvin,
}

impl ViscousClutch {
    /// Its drag coefficient with the bimetal in air at `air`.
    #[must_use]
    pub fn damping(&self, air: Kelvin) -> NewtonMeterSecondsPerRadian {
        let span = self.locked.value() - self.engage.value();
        let x = if span > 0.0 {
            kn_math::det::clamp((air.value() - self.engage.value()) / span, 0.0, 1.0)
        } else if air.value() >= self.locked.value() {
            1.0
        } else {
            0.0
        };
        let s = x * x * (3.0 - 2.0 * x);
        NewtonMeterSecondsPerRadian::new(self.cold.value() * (1.0 + (self.ratio - 1.0) * s))
    }

    /// The torque it passes from the pulley at `input` to the fan at `fan`.
    #[must_use]
    pub fn torque(&self, input: RadiansPerSecond, fan: RadiansPerSecond, air: Kelvin) -> NewtonMeters {
        NewtonMeters::new(self.damping(air).value() * (input.value() - fan.value()))
    }
}
