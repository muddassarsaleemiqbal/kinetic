//! A traction inverter: its losses, and the drive that sets a PMSM's current from its DC link each step.
//!
//! - **Losses** (`machines-electric.md` §5.2): each phase conducts through one device at a time, so conduction takes
//!   `3 (V_0 ⟨|i|⟩ + r_on I_rms²)` with `⟨|i|⟩ = 2Î/π` and `I_rms = Î/√2` for a sinusoidal phase current of peak `Î`;
//!   switching takes `f_sw E_sw (V_dc/V_ref) (I_rms/I_ref)`, `E_sw` the inverter's switching energy (`E_on + E_off +
//!   E_rr`, all six devices) per period at its datasheet's `V_ref` and `I_ref` (the usual linear scaling of a
//!   datasheet's switching energy; Mohan, Undeland & Robbins, *Power Electronics*, 3rd ed., ch. 2's switching loss).
//! - **The voltage it can make** is the space-vector modulator's linear limit, a phase peak of `V_dc/√3`.
//! - **Its DC power** is the shaft's, the stator's copper loss and its own: `P_dc = τ ω_m + P_cu + P_inv`. Negative in
//!   regeneration, it charges the link; once the link trips, the inverter stops and the machine's torque is zero (on
//!   the step it trips, the step's mean: the share of it before the trip). A
//!   spinning machine's back-EMF rectified through the stopped inverter's diodes when its line peak exceeds `V_dc` is
//!   not modelled (§200).

use kn_units::{Amps, Hertz, Joules, NewtonMeters, Ohms, RadiansPerSecond, Seconds, Volts, Watts};

use super::{Foc, Point};
use crate::drive::dc_link::DcLink;

/// A traction inverter's loss data.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Inverter {
    /// A device's knee voltage.
    pub knee: Volts,
    /// A device's on-state resistance.
    pub on: Ohms,
    /// The inverter's switching energy per period at `reference_voltage` and `reference_current`.
    pub switching: Joules,
    /// The DC voltage its switching energy is given at.
    pub reference_voltage: Volts,
    /// The current (RMS) its switching energy is given at.
    pub reference_current: Amps,
    /// Its switching frequency.
    pub frequency: Hertz,
}

impl Inverter {
    /// Its losses at current `i` from a link at `vdc`.
    #[must_use]
    pub fn losses(&self, i: Point, vdc: f64) -> f64 {
        let peak = i.magnitude();
        let mean = 2.0 * peak / core::f64::consts::PI;
        let rms = peak / core::f64::consts::SQRT_2;
        let conduction = 3.0 * (self.knee.value() * mean + self.on.value() * rms * rms);
        let v = vdc / kn_math::det::max(self.reference_voltage.value(), 1e-9);
        let c = rms / kn_math::det::max(self.reference_current.value(), 1e-9);
        conduction + self.frequency.value() * self.switching.value() * v * c
    }
}

/// A PMSM and its inverter, setting the machine's current each step from its link.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TractionDrive {
    foc: Foc,
    inverter: Inverter,
    magnet: f64,
    point: Point,
    torque: f64,
    power: f64,
    loss: f64,
}

impl TractionDrive {
    /// A drive with its magnet at 20 °C, stopped.
    #[must_use]
    pub fn new(foc: Foc, inverter: Inverter) -> Self {
        Self { foc, inverter, magnet: 20.0, point: Point::default(), torque: 0.0, power: 0.0, loss: 0.0 }
    }

    /// Sets the magnet's temperature (°C), which sets its flux.
    pub fn set_magnet(&mut self, celsius: f64) {
        self.magnet = celsius;
    }

    /// The current it set last step.
    #[must_use]
    pub fn point(&self) -> Point {
        self.point
    }

    /// The torque it gave last step.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// The power it drew from its link last step (negative: returned).
    #[must_use]
    pub fn dc_power(&self) -> Watts {
        Watts::new(self.power)
    }

    /// The machine's copper loss and the inverter's losses last step.
    #[must_use]
    pub fn losses(&self) -> Watts {
        Watts::new(self.loss)
    }

    /// Steps it over `dt`: sets the current for `demand` at shaft speed `speed` from `link`'s voltage, steps the link
    /// with the power that draws, and returns the torque. A tripped link gives none.
    pub fn step(
        &mut self,
        demand: NewtonMeters,
        speed: RadiansPerSecond,
        link: &mut DcLink,
        dt: Seconds,
    ) -> NewtonMeters {
        if link.tripped() {
            self.point = Point::default();
            self.torque = 0.0;
            self.power = 0.0;
            self.loss = 0.0;
            link.step(Watts::new(0.0), dt);
            return NewtonMeters::new(0.0);
        }
        let params = *self.foc.params();
        let vdc = link.voltage().value();
        let vmax = vdc / kn_math::det::sqrt(3.0);
        let psi = params.flux_at(self.magnet);
        let we = f64::from(params.pole_pairs) * speed.value();
        self.point = self.foc.command(demand.value(), we, vmax, psi);
        self.torque = params.torque(self.point, psi);
        self.loss = params.copper(self.point) + self.inverter.losses(self.point, vdc);
        self.power = self.torque * speed.value() + self.loss;
        link.step(Watts::new(self.power), dt);
        // On the step the link trips, the inverter ran for the share of the step that brought the link there.
        let share = link.accepted();
        self.torque *= share;
        self.power *= share;
        self.loss *= share;
        NewtonMeters::new(self.torque)
    }
}
