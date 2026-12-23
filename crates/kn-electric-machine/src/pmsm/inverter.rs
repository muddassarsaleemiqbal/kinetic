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
//!   the step it trips, the step's mean: the share of it before the trip), but for what its diodes pass.
//! - **Not driving** ([`Gates`]): its diodes rectify what the magnets make, or its devices short the machine (`coasting`).
//! - **The magnets** (`magnet`) are held against the current every step. Shorted at speed, the machine's flux stops where it is
//!   while its rotor turns on under it, so for its first turns the current swings to `i_d = −(ψ + |λ|) / L_d`, `λ` the flux it
//!   had, twice what it settles to (its resistance left out): that swing is the one held against the magnets.

use kn_units::{Amps, Hertz, Joules, NewtonMeters, Ohms, RadiansPerSecond, Seconds, Volts, Watts};

use super::coasting::{BRIDGE, Behind};
use super::{Foc, Magnet, PmsmParams, Point};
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

/// What an inverter's devices do.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Gates {
    /// Switching: they set the machine's current.
    #[default]
    Driven,
    /// All off: only their diodes conduct.
    Off,
    /// One rail's three all on: the machine shorted.
    Shorted,
}

/// A PMSM and its inverter, setting the machine's current each step from its link.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TractionDrive {
    foc: Foc,
    inverter: Inverter,
    gates: Gates,
    /// The magnets' temperature, °C, what they are made of, and the share of their strength they still have.
    celsius: f64,
    magnet: Option<Magnet>,
    strength: f64,
    /// The stator's resistance, a multiple of what it is at 20 °C.
    hot: f64,
    /// Whether its diodes were conducting, and whether it was already shorted.
    rectifying: bool,
    settled: bool,
    point: Point,
    torque: f64,
    power: f64,
    loss: f64,
    copper: f64,
    /// Its iron's loss at one electrical radian a second and one volt-second of flux, and its iron's loss last step, W.
    #[serde(default)]
    iron: f64,
    #[serde(default)]
    core: f64,
    /// Its devices' own loss last step, W, and the share of its current its controller allows it (`drive::heatsink`).
    #[serde(default)]
    devices: f64,
    #[serde(default = "whole")]
    allowed: f64,
}

/// All of it.
const fn whole() -> f64 {
    1.0
}

impl TractionDrive {
    /// A drive at 20 °C, stopped, its magnets never losing strength for good.
    #[must_use]
    pub fn new(foc: Foc, inverter: Inverter) -> Self {
        Self {
            foc,
            inverter,
            gates: Gates::Driven,
            celsius: 20.0,
            magnet: None,
            strength: 1.0,
            hot: 1.0,
            rectifying: false,
            settled: false,
            point: Point::default(),
            torque: 0.0,
            power: 0.0,
            loss: 0.0,
            copper: 0.0,
            iron: 0.0,
            core: 0.0,
            devices: 0.0,
            allowed: 1.0,
        }
    }

    /// The same with magnets of `magnet`, which too much heat and current weaken for good.
    #[must_use]
    pub fn with_magnet(mut self, magnet: Magnet) -> Self {
        self.magnet = Some(magnet);
        self
    }

    /// The same with iron that loses `iron · ω_e^1.5 · λ²` watts to its stator's flux linkage `λ` (V·s) turning at `ω_e`
    /// electrical radians a second (Steinmetz's law with the usual exponents of electrical steel between its hysteresis, `ω`, and
    /// its eddy currents, `ω²`), and its bearings and air with it. The shaft pays for it, driven, coasting or braking.
    #[must_use]
    pub fn with_iron(mut self, iron: f64) -> Self {
        self.iron = iron;
        self
    }

    /// Sets the magnets' temperature (°C), which sets their flux.
    pub fn set_magnet(&mut self, celsius: f64) {
        self.celsius = celsius;
    }

    /// Sets the stator's resistance as a multiple of its resistance at 20 °C (`thermal::copper_factor`).
    pub fn set_resistance(&mut self, hot: f64) {
        self.hot = hot;
    }

    /// Allows it the share `allowed` of its rated current, its devices being too hot for more.
    pub const fn allow(&mut self, allowed: f64) {
        self.allowed = allowed.clamp(0.0, 1.0);
    }

    /// What its devices alone lost last step.
    #[must_use]
    pub const fn device_loss(&self) -> Watts {
        Watts::new(self.devices)
    }

    /// Sets what its devices do. Its link tripped, a driven one is off.
    pub fn set_gates(&mut self, gates: Gates) {
        self.gates = gates;
    }

    /// What its devices do.
    #[must_use]
    pub fn gates(&self) -> Gates {
        self.gates
    }

    /// Whether its diodes carried the machine's current into the link last step.
    #[must_use]
    pub fn rectifying(&self) -> bool {
        self.rectifying
    }

    /// The share of their strength its magnets still have, once cool again.
    #[must_use]
    pub fn strength(&self) -> f64 {
        self.strength
    }

    /// Its magnets' flux linkage now, V·s/rad: their temperature's and what they have lost.
    #[must_use]
    pub fn flux(&self) -> f64 {
        self.foc.params().flux_at(self.celsius) * self.strength
    }

    /// The current in the machine last step.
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

    /// The machine's copper and iron losses and the inverter's last step.
    #[must_use]
    pub fn losses(&self) -> Watts {
        Watts::new(self.loss)
    }

    /// Its iron's loss alone.
    #[must_use]
    pub fn core(&self) -> Watts {
        Watts::new(self.core)
    }

    /// The torque its iron holds its shaft back by, turning at `speed`.
    fn drag(&self, speed: f64) -> f64 {
        let params = self.foc.params();
        let (p, flux) = (f64::from(params.pole_pairs), params.linkage(self.point, self.flux()));
        self.iron * p * kn_math::det::sqrt(p * speed.abs()) * flux * flux
    }

    /// The machine's copper loss alone.
    #[must_use]
    pub fn copper(&self) -> Watts {
        Watts::new(self.copper)
    }

    /// Steps it over `dt`: sets the current for `demand` at shaft speed `speed` from `link`'s voltage, steps the link
    /// with the power that draws, and returns the torque. A tripped link stops it, all but its diodes.
    pub fn step(
        &mut self,
        demand: NewtonMeters,
        speed: RadiansPerSecond,
        link: &mut DcLink,
        dt: Seconds,
    ) -> NewtonMeters {
        let gates = if self.gates == Gates::Driven && link.tripped() { Gates::Off } else { self.gates };
        if gates != Gates::Off {
            self.rectifying = false;
        }
        self.devices = 0.0;
        let peak = match gates {
            // What it is asked for at its shaft, its iron's drag on top.
            Gates::Driven => {
                let drag = if speed.value() < 0.0 { -self.drag(speed.value()) } else { self.drag(speed.value()) };
                self.drive(demand.value() + drag, speed.value(), link, dt)
            }
            Gates::Off => self.rectify(speed.value(), link, dt),
            Gates::Shorted => self.short(speed.value(), link, dt),
        };
        self.settled = gates == Gates::Shorted;
        let drag = self.drag(speed.value());
        self.core = drag * speed.value().abs();
        self.loss += self.core;
        self.torque -= if speed.value() < 0.0 { -drag } else { drag };
        self.weaken(peak);
        NewtonMeters::new(self.torque)
    }

    /// The machine at shaft speed `speed` behind the inverter's devices.
    fn behind(&self, speed: f64) -> Behind {
        let params = self.foc.params();
        let we = f64::from(params.pole_pairs) * speed;
        Behind::new(params, we, self.flux(), self.hot, (self.inverter.knee.value(), self.inverter.on.value()))
    }

    /// The inverter switching. The direct-axis current its magnets saw.
    fn drive(&mut self, demand: f64, speed: f64, link: &mut DcLink, dt: Seconds) -> f64 {
        let params = *self.foc.params();
        let vdc = link.voltage().value();
        let vmax = vdc / kn_math::det::sqrt(3.0);
        let psi = self.flux();
        let we = f64::from(params.pole_pairs) * speed;
        self.point = if self.allowed < 1.0 {
            Foc::new(PmsmParams { current: params.current * self.allowed, ..params }).command(demand, we, vmax, psi)
        } else {
            self.foc.command(demand, we, vmax, psi)
        };
        self.torque = params.torque(self.point, psi);
        self.copper = params.copper(self.point) * self.hot;
        self.devices = self.inverter.losses(self.point, vdc);
        self.loss = self.copper + self.devices;
        self.power = self.torque * speed + self.loss;
        link.step(Watts::new(self.power), dt);
        // On the step the link trips, the inverter ran for the share of the step that brought the link there.
        let share = link.accepted();
        self.torque *= share;
        self.power *= share;
        self.loss *= share;
        self.devices *= share;
        self.copper *= share;
        self.point.id
    }

    /// Only its diodes conducting. The direct-axis current its magnets saw.
    fn rectify(&mut self, speed: f64, link: &mut DcLink, dt: Seconds) -> f64 {
        let machine = self.behind(speed);
        let running = self.rectifying || machine.current(link.voltage().value(), false) > 0.0;
        let took = link.rectify(|v| BRIDGE * machine.current(v, running), dt);
        let i = took / BRIDGE;
        let vdc = link.voltage().value();
        self.rectifying = i > 1e-6;
        if !self.rectifying {
            (self.point, self.torque, self.power, self.loss, self.copper) = (Point::default(), 0.0, 0.0, 0.0, 0.0);
            return 0.0;
        }
        self.point = turned(machine.point(vdc, i), speed);
        self.torque = -machine.shaft(vdc, i) / speed;
        self.loss = machine.lost(i);
        self.copper = self.foc.params().copper(self.point) * self.hot;
        self.devices = (self.loss - self.copper).max(0.0);
        self.power = -took * vdc;
        self.point.id
    }

    /// Its machine shorted. The direct-axis current its magnets saw, the first swing's on the step it is shorted.
    fn short(&mut self, speed: f64, link: &mut DcLink, dt: Seconds) -> f64 {
        link.step(Watts::ZERO, dt);
        let params = *self.foc.params();
        let before = params.linkage(self.point, self.flux());
        self.point = turned(self.behind(speed).shorted(), speed);
        self.torque = params.torque(self.point, self.flux());
        self.power = 0.0;
        self.loss = -self.torque * speed;
        self.copper = params.copper(self.point) * self.hot;
        self.devices = (self.loss - self.copper).max(0.0);
        if self.settled || speed.abs() < 1e-9 { self.point.id } else { -(self.flux() + before) / params.ld.value() }
    }

    /// Holds the magnets against direct-axis current `id`.
    fn weaken(&mut self, id: f64) {
        let Some(magnet) = &self.magnet else { return };
        let params = self.foc.params();
        let reaction = params.ld.value() * id / kn_math::det::max(params.flux.value(), 1e-12);
        self.strength = kn_math::det::min(self.strength, magnet.holds(self.celsius, reaction));
    }
}

/// `point` for a shaft turning at `speed`: backwards, its quadrature current turns round.
fn turned(point: Point, speed: f64) -> Point {
    if speed < 0.0 { Point { iq: -point.iq, ..point } } else { point }
}
