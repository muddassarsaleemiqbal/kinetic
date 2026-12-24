//! A three-phase load, star-connected to its neutral: each phase a constant impedance (resistance and inductance),
//! sized from its power and power factor at rated voltage, so balanced and unbalanced loads are the same element.

use kn_math::Complex;
use kn_units::{Amps, Volts, Watts};

use kn_net_core::stamp::{add, at, between};
use kn_net_core::{Ctx, Element, Node};

/// A star-connected load. Terminals: a, b, c, n.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Load {
    terminals: [Node; 4],
    resistance: [f64; 3],
    inductance: [f64; 3],
    rated: Volts,
    /// Whether each phase is switched on.
    pub on: [bool; 3],
    currents: [Complex; 3],
    voltages: [Complex; 3],
}

impl Load {
    /// Each phase `power[k]` at power factor `pf` (lagging) and phase voltage `rated`, at electrical frequency
    /// `omega` (rad/s). A phase of zero power draws nothing.
    #[must_use]
    pub fn star(terminals: [Node; 4], power: [Watts; 3], pf: f64, rated: Volts, omega: f64) -> Self {
        let mut resistance = [0.0; 3];
        let mut inductance = [0.0; 3];
        let pf = kn_math::det::max(kn_math::det::min(pf, 1.0), 0.05);
        let sin = libm::sqrt(1.0 - pf * pf);
        for k in 0..3 {
            let p = power.get(k).map_or(0.0, |w| w.value());
            if p > 0.0 {
                // |Z| = U² / S with S = P / pf; R = |Z| pf, X = |Z| sin φ.
                let z = rated.value() * rated.value() * pf / p;
                if let (Some(r), Some(l)) = (resistance.get_mut(k), inductance.get_mut(k)) {
                    *r = z * pf;
                    *l = z * sin / omega;
                }
            }
        }
        Self {
            terminals,
            resistance,
            inductance,
            rated,
            on: [true; 3],
            currents: [Complex::ZERO; 3],
            voltages: [Complex::ZERO; 3],
        }
    }

    fn admittance(&self, ctx: &Ctx, k: usize) -> Complex {
        let r = self.resistance.get(k).copied().unwrap_or(0.0);
        let l = self.inductance.get(k).copied().unwrap_or(0.0);
        if r <= 0.0 || !self.on.get(k).copied().unwrap_or(false) {
            return Complex::ZERO;
        }
        Complex::ONE / Complex::new(r, ctx.omega.value() * l)
    }

    /// Each phase's current (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// Each phase's voltage to the load's neutral (RMS).
    #[must_use]
    pub fn voltages(&self) -> [Volts; 3] {
        self.voltages.map(|c| Volts::new(c.abs()))
    }

    /// Each phase's real power.
    #[must_use]
    pub fn powers(&self) -> [Watts; 3] {
        core::array::from_fn(|k| {
            let (v, i) = (self.voltages.get(k).copied(), self.currents.get(k).copied());
            Watts::new(v.zip(i).map_or(0.0, |(v, i)| (v * i.conj()).re))
        })
    }

    /// Each phase's voltage as a fraction of rated: a lamp bank's brightness follows it.
    #[must_use]
    pub fn voltage_fraction(&self) -> [f64; 3] {
        self.voltages.map(|c| c.abs() / self.rated.value())
    }
}

impl Element<Complex> for Load {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        for k in 0..3 {
            let y = self.admittance(ctx, k);
            between(flows, jac, 4, (k, 3), (at(v, k) - at(v, 3)) * y, y);
        }
    }

    fn flows(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], _: &mut Vec<Complex>) {
        for k in 0..3 {
            let i = (at(v, k) - at(v, 3)) * self.admittance(ctx, k);
            add(flows, k, i);
            add(flows, 3, Complex::ZERO - i);
        }
    }

    // Its commit is a function of its potentials and the step alone (exact latency).
    fn steady(&self) -> bool {
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        for k in 0..3 {
            let u = at(v, k) - at(v, 3);
            let i = u * self.admittance(ctx, k);
            if let (Some(vk), Some(ik)) = (self.voltages.get_mut(k), self.currents.get_mut(k)) {
                *vk = u;
                *ik = i;
            }
        }
    }
}
