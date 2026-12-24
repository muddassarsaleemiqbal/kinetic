//! A line or cable: conductors side by side, each its resistance and inductance (mutual coupling between
//! conductors is folded into each one's inductance, the usual cable-data form; IEC 60909-2 lists per-km values).
//!
//! Each conductor's resistance follows its temperature (copper's 0.00393 /K, IEC 60028), set from its heat node
//! in a heat network by [`Line::set_temperatures`]; its I²R losses are read by [`Line::losses`] to heat it.

use kn_math::Complex;
use kn_units::{Amps, Henries, Kelvin, Ohms, Watts};

use kn_net_core::stamp::{add, at, between};
use kn_net_core::{Ctx, Element, Node};

/// Copper's temperature coefficient of resistance at 20 °C, 1/K.
const ALPHA: f64 = 0.003_93;

/// A line of up to four conductors (A, B, C and the neutral). Terminals: each conductor's start, then each end.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Line {
    terminals: Vec<Node>,
    r20: Ohms,
    inductance: Henries,
    temperatures: [f64; 4],
    currents: [Complex; 4],
}

impl Line {
    /// Conductors from `from[k]` to `to[k]`, each `r20` (at 20 °C) and `inductance`.
    #[must_use]
    pub fn new(from: &[Node], to: &[Node], r20: Ohms, inductance: Henries) -> Self {
        let n = from.len().min(to.len()).min(4);
        let mut terminals: Vec<Node> = from.iter().take(n).copied().collect();
        terminals.extend(to.iter().take(n));
        Self { terminals, r20, inductance, temperatures: [293.15; 4], currents: [Complex::ZERO; 4] }
    }

    fn conductors(&self) -> usize {
        self.terminals.len() / 2
    }

    fn impedance(&self, ctx: &Ctx, k: usize) -> Complex {
        let t = self.temperatures.get(k).copied().unwrap_or(293.15);
        Complex::new(self.r20.value() * (1.0 + ALPHA * (t - 293.15)), ctx.omega.value() * self.inductance.value())
    }

    /// Sets each conductor's temperature.
    pub fn set_temperatures(&mut self, t: [Kelvin; 4]) {
        self.temperatures = t.map(Kelvin::value);
    }

    /// Each conductor's current (RMS), start to end.
    #[must_use]
    pub fn currents(&self) -> [Amps; 4] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// Each conductor's current phasor.
    #[must_use]
    pub fn phasors(&self) -> [Complex; 4] {
        self.currents
    }

    /// Each conductor's I²R loss.
    #[must_use]
    pub fn losses(&self) -> [Watts; 4] {
        core::array::from_fn(|k| {
            let i = self.currents.get(k).map_or(0.0, |c| c.norm_sqr());
            let t = self.temperatures.get(k).copied().unwrap_or(293.15);
            Watts::new(i * self.r20.value() * (1.0 + ALPHA * (t - 293.15)))
        })
    }
}

impl Element<Complex> for Line {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let (n, m) = (self.conductors(), self.terminals.len());
        for k in 0..n {
            let y = Complex::ONE / self.impedance(ctx, k);
            between(flows, jac, m, (k, k + n), (at(v, k) - at(v, k + n)) * y, y);
        }
    }

    fn flows(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], _: &mut Vec<Complex>) {
        let n = self.conductors();
        for k in 0..n {
            let i = (at(v, k) - at(v, k + n)) * (Complex::ONE / self.impedance(ctx, k));
            add(flows, k, i);
            add(flows, k + n, Complex::ZERO - i);
        }
    }

    // Its commit is a function of its potentials and the step alone (exact latency).
    fn steady(&self) -> bool {
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let n = self.conductors();
        for k in 0..n {
            let i = (at(v, k) - at(v, k + n)) / self.impedance(ctx, k);
            if let Some(c) = self.currents.get_mut(k) {
                *c = i;
            }
        }
    }
}
