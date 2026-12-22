//! A volume of gas that moves: what a cylinder's chamber and a brake chamber hold, its mass, pressure and temperature
//! its state. The first law for an open system whose wall does work (Moran and Shapiro, *Fundamentals of Engineering
//! Thermodynamics*, §4.11; Beater, *Pneumatic Drives*, §2.2), over a step from `(p₀, V₀)` to `(p, V)`:
//!
//! `(p V − p₀ V₀) / (γ − 1) + p (V − V₀) = c_p T_s Δm + U A (T_a − T) Δt`,
//!
//! `T_s` the temperature of the gas crossing in (the supply's filling, its own emptying). Isothermal walls hold `T`, and
//! the mass is `p V / (R T)`. The walls' heat and the source temperature are the step's start's, as `receiver.rs`'s, so
//! the mass flow is a function of the pressure and the volume alone; a wall that does not move is a receiver.

use kn_units::Kilograms;

use super::air::{ATMOSPHERE, Gas};
use super::receiver::Walls;

/// The gas in one moving chamber.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Space {
    gas: Gas,
    walls: Walls,
    around: f64,
    /// Volume, absolute pressure, mass and temperature at the last commit.
    volume: f64,
    pressure: f64,
    mass: f64,
    temperature: f64,
}

impl Space {
    /// `volume` (m³) of `gas` behind `walls`, at rest at the atmosphere and at `around` (K).
    pub(crate) fn new(volume: f64, gas: Gas, walls: Walls, around: f64) -> Self {
        let pressure = ATMOSPHERE.value();
        let mass = pressure * volume / (gas.constant.value() * around);
        Self { gas, walls, around, volume, pressure, mass, temperature: around }
    }

    /// Puts it at rest at another `volume`, at the pressure and temperature it is at.
    pub(crate) fn place(&mut self, volume: f64) {
        self.volume = volume;
        self.mass = self.pressure * volume / (self.gas.constant.value() * self.temperature);
    }

    /// Fills it to gauge pressure `gauge` at the temperature round it.
    pub(crate) fn charge(&mut self, gauge: f64) {
        self.pressure = gauge + ATMOSPHERE.value();
        self.temperature = self.around;
        self.place(self.volume);
    }

    /// The gas it holds.
    pub(crate) fn mass(&self) -> Kilograms {
        Kilograms::new(self.mass)
    }

    /// Its gas's temperature, K.
    pub(crate) fn temperature(&self) -> f64 {
        self.temperature
    }

    /// The mass flow in over a step of `dt` that ends at gauge pressure `gauge` and volume `volume`, and its slopes in
    /// each.
    pub(crate) fn flow(&self, gauge: f64, volume: f64, dt: f64) -> (f64, f64, f64) {
        let p = gauge + ATMOSPHERE.value();
        let r = self.gas.constant.value();
        if self.walls == Walls::Isothermal {
            let k = 1.0 / (r * self.around * dt);
            return (k * (p * volume - self.pressure * self.volume), k * volume, k * p);
        }
        let heat = match self.walls {
            Walls::Conducting(ua) => ua.value() * (self.around - self.temperature),
            Walls::Isothermal | Walls::Insulated => 0.0,
        };
        let c = 1.0 / (self.gas.gamma - 1.0);
        let grown = volume - self.volume;
        let energy = (c * (p * volume - self.pressure * self.volume) + p * grown) / dt - heat;
        // Filling, the gas crossing in is the supply's; emptying, its own. The two meet at no flow.
        let source = self.gas.specific_heat().value() * if energy >= 0.0 { self.around } else { self.temperature };
        let k = 1.0 / (source * dt);
        (energy / source, k * (c * volume + grown), k * (c + 1.0) * p)
    }

    /// Ends a step of `dt` at `gauge` and `volume`.
    pub(crate) fn commit(&mut self, gauge: f64, volume: f64, dt: f64) {
        self.mass += self.flow(gauge, volume, dt).0 * dt;
        self.pressure = gauge + ATMOSPHERE.value();
        self.volume = volume;
        self.temperature = if self.walls == Walls::Isothermal || self.mass <= 0.0 {
            self.around
        } else {
            self.pressure * volume / (self.mass * self.gas.constant.value())
        };
    }
}
