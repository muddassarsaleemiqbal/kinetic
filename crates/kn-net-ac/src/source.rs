//! A three-phase source: an EMF phasor in each phase behind its own impedance, star-connected: a utility's infinite
//! bus behind its short-circuit impedance, a drive's output stage, or a synchronous machine's sub-transient EMF behind
//! `R + j X″` set each step by its own model (`kn-electric-machine`; `machines-electric.md` §4.1, "Stamping").
//!
//! Its EMFs are set from outside and its impedance is fixed, so it is linear and stamps exactly: a Norton current
//! `E / Z` into each phase's terminal behind `1 / Z` (Ho, Ruehli & Brennan, 1975). The reactance follows the network's
//! frequency (`X = ω L`).

use kn_math::Complex;
use kn_units::{Amps, Henries, Ohms, Volts};

use super::phase;
use kn_net_core::stamp::{add, at, between};
use kn_net_core::{Ctx, Element, Node};

/// A source. Terminals: a, b, c and its star point.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Source {
    terminals: [Node; 4],
    emf: [Complex; 3],
    resistance: f64,
    inductance: f64,
    currents: [Complex; 3],
    voltages: [Complex; 3],
}

impl Source {
    /// A balanced source of phase EMF `emf` (RMS, line to star) with phase A at `angle`, behind `resistance` and
    /// `inductance` in each phase.
    #[must_use]
    pub fn balanced(terminals: [Node; 4], emf: Volts, angle: f64, resistance: Ohms, inductance: Henries) -> Self {
        let mut s = Self {
            terminals,
            emf: [Complex::ZERO; 3],
            resistance: resistance.value(),
            inductance: inductance.value(),
            currents: [Complex::ZERO; 3],
            voltages: [Complex::ZERO; 3],
        };
        s.set_balanced(emf, angle);
        s
    }

    /// Sets a balanced set of EMFs: phase A at `angle`, B lagging it by 120°, C by 240°.
    pub fn set_balanced(&mut self, emf: Volts, angle: f64) {
        let a = Complex::polar(emf.value(), angle);
        self.emf = core::array::from_fn(|k| a * phase(k));
    }

    /// Sets each phase's EMF phasor (RMS, line to star).
    pub fn set_emf(&mut self, emf: [Complex; 3]) {
        self.emf = emf;
    }

    /// Each phase's EMF phasor.
    #[must_use]
    pub fn emf(&self) -> [Complex; 3] {
        self.emf
    }

    fn admittance(&self, ctx: &Ctx) -> Complex {
        let z = Complex::new(self.resistance, ctx.omega.value() * self.inductance);
        if z.norm_sqr() > 0.0 { Complex::ONE / z } else { Complex::ZERO }
    }

    /// The current out of each phase terminal at the last commit (phasor, RMS).
    #[must_use]
    pub fn current_phasors(&self) -> [Complex; 3] {
        self.currents
    }

    /// The current out of each phase terminal (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// Each terminal's voltage to the star point at the last commit (phasor, RMS).
    #[must_use]
    pub fn voltages(&self) -> [Complex; 3] {
        self.voltages
    }

    /// The complex power it delivers at its terminals, `Σ V I*`.
    #[must_use]
    pub fn power(&self) -> Complex {
        self.voltages.iter().zip(&self.currents).fold(Complex::ZERO, |s, (&v, &i)| s + v * i.conj())
    }
}

impl Element<Complex> for Source {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let y = self.admittance(ctx);
        for (k, &e) in self.emf.iter().enumerate() {
            // Each phase: a branch from its terminal to the star point, and its EMF's Norton current out of the
            // terminal.
            between(flows, jac, 4, (k, 3), (at(v, k) - at(v, 3)) * y, y);
            add(flows, k, -(e * y));
            add(flows, 3, e * y);
        }
    }

    // Its commit is a function of its potentials and the step alone.
    fn steady(&self) -> bool {
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let y = self.admittance(ctx);
        for k in 0..3 {
            let u = at(v, k) - at(v, 3);
            let e = self.emf.get(k).copied().unwrap_or(Complex::ZERO);
            if let (Some(c), Some(w)) = (self.currents.get_mut(k), self.voltages.get_mut(k)) {
                *c = (e - u) * y;
                *w = u;
            }
        }
    }
}
