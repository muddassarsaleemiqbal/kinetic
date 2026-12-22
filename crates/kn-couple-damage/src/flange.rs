//! A pipe's flange that leaks (`damage-wear-structure.md` §4.1): the line's pressure and what the pipe pulls at it with take its
//! gasket's pressing off it, and where it opens is an orifice from the line to the atmosphere. Its worst bolt broken, the rest
//! follow one by one, and the joint is parted: the pipe's whole bore stands open.

use kn_net_core::{Handle, Network, Node};
use kn_net_fluid::{Fluid, Orifice};
use kn_structure::{Flange, Pulls};
use kn_units::{CubicMetersPerSecond, Pascals, SquareMeters};

/// A flange on a line.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FlangeLeak {
    /// The flange, its bolts as tight as they are now.
    pub flange: Flange,
    /// The pipe's bore.
    pub bore: SquareMeters,
    orifice: Handle<Orifice>,
    line: Node,
    parted: bool,
}

impl FlangeLeak {
    /// Puts `flange` on `line`, a pipe of `bore`.
    pub fn new(net: &mut Network<f64>, flange: Flange, bore: SquareMeters, line: Node, fluid: Fluid) -> Self {
        let orifice = net.add(Orifice::new(line, Node::REFERENCE, SquareMeters::ZERO, fluid));
        Self { flange, bore, orifice, line, parted: false }
    }

    /// After a network step, with the pipe pulling at it by `pulls`: opens the leak to what its gasket leaves. Gives whether it
    /// parted now.
    pub fn sample(&mut self, net: &mut Network<f64>, pulls: &Pulls) -> bool {
        let pressure = Pascals::new(net.potential(self.line));
        let mut now = false;
        if !self.parted && self.flange.breaks(pressure, pulls) {
            let left = self.flange.bolts.saturating_sub(1);
            now = left == 0;
            (self.flange.bolts, self.parted) = (left.max(1), now);
        }
        if let Some(orifice) = net.get_mut(self.orifice) {
            let open = if self.parted { self.bore } else { self.flange.open(pressure, pulls).min(self.bore) };
            orifice.set_area(open);
        }
        now
    }

    /// Whether it has parted.
    #[must_use]
    pub const fn parted(&self) -> bool {
        self.parted
    }

    /// What it leaked at the last step.
    #[must_use]
    pub fn flow(&self, net: &Network<f64>) -> CubicMetersPerSecond {
        net.get(self.orifice).map_or(CubicMetersPerSecond::ZERO, Orifice::flow)
    }
}
