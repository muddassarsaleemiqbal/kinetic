//! An incandescent lamp: a tungsten filament whose resistance rises with its temperature.
//!
//! Tungsten's resistance rises about as `R ∝ T^1.2` over the working range (Rea, *IES Lighting Handbook*, 9th ed.,
//! ch. 6), so a filament cold at 293 K has about a fourteenth of its resistance at 2,700 K: the switch-on surge.
//! The filament heats by `V²/R` and loses heat by radiation, `K (T⁴ − T₀⁴)`, with `K` from the rated power at the
//! rated temperature; its heat capacity gives the rated thermal time constant near the working point,
//! `C = 4 K T³ τ`. The filament's temperature is integrated in sub-steps within each step.

use kn_units::{Amps, Kelvin, Ohms, Volts, Watts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// Tungsten's resistance exponent.
const EXPONENT: f64 = 1.2;
/// The working filament temperature, K.
const HOT: f64 = 2700.0;
/// The room the lamp is in, K.
const ROOM: f64 = 293.15;
/// The filament's time constant near its working point, s.
const TAU: f64 = 0.05;
/// Sub-steps of the filament's heat balance per step.
const SUBSTEPS: u32 = 16;

/// An incandescent lamp.
#[derive(Clone, Debug)]
pub struct Lamp {
    terminals: [Node; 2],
    rated_power: Watts,
    hot_resistance: Ohms,
    temperature: f64,
    /// The filament's conductance at `temperature`, S: fixed through a step's solve, so it is found once a step
    /// rather than at every Newton evaluation (a `pow` each, a fifth of a 10,000-node harness's solve).
    conductance: f64,
    current: Amps,
    voltage: Volts,
}

impl Lamp {
    /// A lamp rated `power` at `voltage`, cold.
    #[must_use]
    pub fn new(a: Node, b: Node, voltage: Volts, power: Watts) -> Self {
        let hot_resistance = Ohms::new(voltage.value() * voltage.value() / power.value());
        let mut lamp = Self {
            terminals: [a, b],
            rated_power: power,
            hot_resistance,
            temperature: ROOM,
            conductance: 0.0,
            current: Amps::ZERO,
            voltage: Volts::ZERO,
        };
        lamp.conductance = 1.0 / lamp.resistance_at(ROOM);
        lamp
    }

    fn resistance_at(&self, t: f64) -> f64 {
        self.hot_resistance.value() * libm::pow(t / HOT, EXPONENT)
    }

    /// The filament's resistance now.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        Ohms::new(self.resistance_at(self.temperature))
    }

    /// The filament's temperature.
    #[must_use]
    pub fn filament(&self) -> Kelvin {
        Kelvin::new(self.temperature).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// The current through it.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The power it takes.
    #[must_use]
    pub fn power(&self) -> Watts {
        self.voltage * self.current
    }

    /// The power it radiates as a fraction of its rating: 1 at its working temperature.
    #[must_use]
    pub fn glow(&self) -> f64 {
        let t = self.temperature;
        (t * t * t * t - ROOM * ROOM * ROOM * ROOM) / (HOT * HOT * HOT * HOT - ROOM * ROOM * ROOM * ROOM)
    }
}

impl Element<f64> for Lamp {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = self.conductance;
        between(flows, jac, 2, (0, 1), g * (at(v, 0) - at(v, 1)), g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let volts = at(v, 0) - at(v, 1);
        self.voltage = Volts::new(volts);
        self.current = Amps::new(volts / self.resistance_at(self.temperature));
        let k = self.rated_power.value() / (HOT * HOT * HOT * HOT - ROOM * ROOM * ROOM * ROOM);
        let c = 4.0 * k * HOT * HOT * HOT * TAU;
        let h = ctx.dt.value() / f64::from(SUBSTEPS);
        for _ in 0..SUBSTEPS {
            let t = self.temperature;
            let heat = volts * volts / self.resistance_at(t) - k * (t * t * t * t - ROOM * ROOM * ROOM * ROOM);
            // Backward Euler on the radiation's slope keeps the stiff sub-step stable.
            let slope = 4.0 * k * t * t * t + EXPONENT * volts * volts / (self.resistance_at(t) * t);
            self.temperature = kn_math::det::max(t + h * heat / (c + h * slope), ROOM);
        }
        self.conductance = 1.0 / self.resistance_at(self.temperature);
    }
}
