//! An incandescent lamp: a tungsten filament whose resistance rises with its temperature.
//!
//! Tungsten's resistance rises about as `R ∝ T^1.2` over the working range (Rea, *IES Lighting Handbook*, 9th ed.,
//! ch. 6), so a filament cold at 293 K has about a fourteenth of its resistance at 2,700 K: the switch-on surge.
//! The filament heats by `V²/R` and loses heat by radiation, `K (T⁴ − T₀⁴)`, with `K` from the rated power at the
//! rated temperature; its heat capacity gives the rated thermal time constant near the working point,
//! `C = 4 K T³ τ`. The filament's temperature is integrated through each step at the step's voltage by the linearly
//! implicit trapezoidal rule (a second-order Rosenbrock step, Hairer & Wanner, *Solving Ordinary Differential
//! Equations II*, 2nd ed., section IV.7), in as many sub-steps as its change and its stiffness need: one near its
//! working point, up to 64 when switched on cold, where it heats at about 190,000 K/s.

use kn_units::{Amps, Kelvin, Ohms, Volts, Watts};

use kn_net_core::stamp::{at, conductance, whole};
use kn_net_core::{Branch, Ctx, Element, Line, Node};

/// Tungsten's resistance exponent.
const EXPONENT: f64 = 1.2;
/// The working filament temperature, K.
const HOT: f64 = 2700.0;
/// The room the lamp is in, K.
const ROOM: f64 = 293.15;
/// The filament's time constant near its working point, s.
const TAU: f64 = 0.05;
/// Sub-steps of the filament's heat balance per step, at most.
const SUBSTEPS: u32 = 64;
/// The most a sub-step may change the filament's temperature, as a fraction of it.
const RISE: f64 = 0.01;
/// The most a sub-step may be of the heat balance's own time `C / slope`: the trapezoidal rule's error grows as its
/// cube.
const STIFF: f64 = 0.5;

/// An incandescent lamp.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Lamp {
    terminals: [Node; 2],
    rated_power: Watts,
    hot_resistance: Ohms,
    temperature: f64,
    /// The filament's resistance at `temperature`, Ω: fixed through a step's solve, so it is found once a step (a
    /// `pow`) rather than at every Newton evaluation and twice in each of the heat balance's sub-steps.
    resistance: f64,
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
            resistance: 0.0,
            current: Amps::ZERO,
            voltage: Volts::ZERO,
        };
        lamp.resistance = lamp.resistance_at(ROOM);
        lamp
    }

    fn resistance_at(&self, t: f64) -> f64 {
        self.hot_resistance.value() * libm::pow(t / HOT, EXPONENT)
    }

    /// The filament's resistance now.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        Ohms::new(self.resistance)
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

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        lines[0] = conductance(v, (0, 1), 1.0 / self.resistance);
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let volts = at(v, 0) - at(v, 1);
        self.voltage = Volts::new(volts);
        self.current = Amps::new(volts / self.resistance);
        if volts == 0.0 && self.temperature == ROOM {
            return;
        }
        let k = self.rated_power.value() / (HOT * HOT * HOT * HOT - ROOM * ROOM * ROOM * ROOM);
        let c = 4.0 * k * HOT * HOT * HOT * TAU;
        // The heat flowing in and its fall per kelvin, at temperature `t` and resistance `r`.
        let balance = |t: f64, r: f64| {
            let heat = volts * volts / r - k * (t * t * t * t - ROOM * ROOM * ROOM * ROOM);
            (heat, 4.0 * k * t * t * t + EXPONENT * volts * volts / (r * t))
        };
        let dt = ctx.dt.value();
        let (heat, slope) = balance(self.temperature, self.resistance);
        let change = (dt * heat / (c + 0.5 * dt * slope)).abs();
        let mut n = 1;
        while n < SUBSTEPS && (change > RISE * self.temperature * f64::from(n) || dt * slope > STIFF * c * f64::from(n))
        {
            n *= 2;
        }
        let h = dt / f64::from(n);
        for _ in 0..n {
            let t = self.temperature;
            let (heat, slope) = balance(t, self.resistance);
            let next = kn_math::det::max(t + h * heat / (c + 0.5 * h * slope), ROOM);
            if next != t {
                self.temperature = next;
                self.resistance = self.resistance_at(next);
            }
        }
    }
}
