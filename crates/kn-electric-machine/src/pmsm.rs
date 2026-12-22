//! The permanent-magnet synchronous machine and its traction inverter (`motor_pm`, `inverter_traction`;
//! `machines-electric.md` §5).
//!
//! - **The machine** in its rotor's `d–q` frame (Krause, Wasynczuk, Sudhoff & Pekarek, *Analysis of Electric Machinery
//!   and Drive Systems*, 3rd ed., 2013, its permanent-magnet machine chapter, which `machines-electric.md` gives as ch. 6;
//!   amplitude-invariant transform, currents and voltages as phase peaks): in the steady state `v_d = R_s i_d − ω_e L_q i_q`, `v_q = R_s i_q + ω_e (L_d i_d + ψ_f)`,
//!   and `τ = (3/2) p (ψ_f i_q + (L_d − L_q) i_d i_q)`. The magnet's flux falls with its temperature,
//!   `ψ_f(T) = ψ_f,20 (1 + α_Br (T − 20 °C))`.
//! - **Its current controller** is far faster than a step (a current loop's bandwidth of 0.5–2 kHz against 240 Hz), so
//!   each step the inverter sets the current that the steady locus gives (`foc`): maximum torque per ampere below base
//!   speed, field weakening along the voltage limit above it, maximum torque per volt where the current limit no longer
//!   binds.
//! - **The inverter** (`inverter`) takes its conduction and switching losses and the machine's copper loss from its DC
//!   link with the shaft's power, and stops when the link trips.
//! - **Not driven** (`coasting`), a turning machine brakes itself: through the inverter's diodes, or shorted by its devices.
//! - **The magnets** (`magnet`) lose strength for good where they are too hot for the current against them.

mod coasting;
pub mod foc;
pub mod inverter;
pub mod magnet;

use kn_units::{Amps, Henries, Ohms, VoltSecondsPerRadian};

pub use foc::Foc;
pub use inverter::{Gates, Inverter, TractionDrive};
pub use magnet::Magnet;

/// A PMSM's parameters.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PmsmParams {
    /// Pole pairs.
    pub pole_pairs: u8,
    /// The direct-axis inductance.
    pub ld: Henries,
    /// The quadrature-axis inductance.
    pub lq: Henries,
    /// The magnet's flux linkage at 20 °C (phase peak; volts per electrical radian per second).
    pub flux: VoltSecondsPerRadian,
    /// The magnet's remanence coefficient `α_Br`, per kelvin (about −0.0011 for NdFeB).
    pub remanence: f64,
    /// The stator's resistance per phase.
    pub rs: Ohms,
    /// The inverter's current limit (phase peak).
    pub current: Amps,
}

/// A current in the rotor's frame (phase peaks, amperes).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Point {
    /// The direct-axis current.
    pub id: f64,
    /// The quadrature-axis current.
    pub iq: f64,
}

impl Point {
    /// Its magnitude.
    #[must_use]
    pub fn magnitude(&self) -> f64 {
        kn_math::det::sqrt(self.id * self.id + self.iq * self.iq)
    }
}

impl PmsmParams {
    /// The magnet's flux linkage at `celsius`.
    #[must_use]
    pub fn flux_at(&self, celsius: f64) -> f64 {
        self.flux.value() * (1.0 + self.remanence * (celsius - 20.0))
    }

    /// The torque at current `i` with magnet flux `psi`.
    #[must_use]
    pub fn torque(&self, i: Point, psi: f64) -> f64 {
        let p = f64::from(self.pole_pairs);
        1.5 * p * (psi * i.iq + (self.ld.value() - self.lq.value()) * i.id * i.iq)
    }

    /// The stator's flux linkage at current `i` with magnet flux `psi`, its size.
    #[must_use]
    pub fn linkage(&self, i: Point, psi: f64) -> f64 {
        let (d, q) = (self.ld.value() * i.id + psi, self.lq.value() * i.iq);
        kn_math::det::sqrt(d * d + q * q)
    }

    /// The steady terminal voltages `(v_d, v_q)` at current `i`, electrical speed `we` and magnet flux `psi`.
    #[must_use]
    pub fn voltage(&self, i: Point, we: f64, psi: f64) -> (f64, f64) {
        let r = self.rs.value();
        (r * i.id - we * self.lq.value() * i.iq, r * i.iq + we * (self.ld.value() * i.id + psi))
    }

    /// The stator's copper loss at current `i`, `(3/2) R_s |i|²`.
    #[must_use]
    pub fn copper(&self, i: Point) -> f64 {
        1.5 * self.rs.value() * (i.id * i.id + i.iq * i.iq)
    }
}

#[cfg(test)]
mod tests;
