//! A star of three capacitors from the phases to a common terminal: a power-factor correction bank (its star point
//! left free), or a cable's or a winding's capacitance to earth (its star point the earth), which carries an
//! unearthed (IT) system's first earth-fault current (validation AC-12 (c)). Each phase is `Y = jωC` at the
//! network's frequency.

use kn_math::Complex;
use kn_units::{Amps, Farads};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// A capacitor star. Terminals: a, b, c and the star point.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CapacitorStar {
    terminals: [Node; 4],
    capacitance: Farads,
    currents: [Complex; 3],
}

impl CapacitorStar {
    /// `capacitance` from each phase to the star point.
    #[must_use]
    pub fn new(terminals: [Node; 4], capacitance: Farads) -> Self {
        Self { terminals, capacitance, currents: [Complex::ZERO; 3] }
    }

    fn admittance(&self, ctx: &Ctx) -> Complex {
        Complex::new(0.0, ctx.omega.value() * self.capacitance.value())
    }

    /// Each phase's current, from the phase into the star (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// Each phase's current phasor, from the phase into the star.
    #[must_use]
    pub fn current_phasors(&self) -> [Complex; 3] {
        self.currents
    }
}

impl Element<Complex> for CapacitorStar {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let y = self.admittance(ctx);
        for k in 0..3 {
            between(flows, jac, 4, (k, 3), (at(v, k) - at(v, 3)) * y, y);
        }
    }

    // Its commit is a function of its potentials and the step alone (exact latency).
    fn steady(&self) -> bool {
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let y = self.admittance(ctx);
        self.currents = core::array::from_fn(|k| (at(v, k) - at(v, 3)) * y);
    }
}
