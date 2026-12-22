//! Three currents pushed into a network whatever its voltage: what a drive's bridge is to its supply at each of its harmonics, on a network
//! solved at that harmonic's frequency (Arrillaga & Watson, *Power System Harmonics*, 2nd ed., 2003, ch. 6: the current-source method). Its
//! reactors' and capacitors' own laws follow that network's frequency, so a bank that resonates with its transformer does so there.

use kn_math::Complex;

use kn_net_core::stamp::add;
use kn_net_core::{Ctx, Element, Node};

/// Current sources out of a, b and c into the reference. Terminals: a, b, c.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Injection {
    terminals: [Node; 3],
    /// What it draws from each, phasors, RMS.
    pub draws: [Complex; 3],
}

impl Injection {
    /// One that draws nothing yet.
    #[must_use]
    pub const fn new(terminals: [Node; 3]) -> Self {
        Self { terminals, draws: [Complex::ZERO; 3] }
    }
}

impl Element<Complex> for Injection {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, _: &[Complex], flows: &mut [Complex], _: &mut [Complex]) {
        for (k, i) in self.draws.into_iter().enumerate() {
            add(flows, k, i);
        }
    }

    fn commit(&mut self, _: &Ctx, _: &[Complex]) {}
}
