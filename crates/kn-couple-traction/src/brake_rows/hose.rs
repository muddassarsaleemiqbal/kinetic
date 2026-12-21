//! The brake hoses between two wagons: the gas pipe joining their brake pipes, and a vent at each end. While the wagons
//! are coupled the vents are shut and the pipe carries the brake pipe's air; when their knuckle shears the hoses pull
//! apart, the pipe is cut through and both ends open to the atmosphere, so the brake pipe on each side empties and
//! every distributor on both halves applies its full emergency brake (`rail.md` §5.2).

use kn_net_core::{Handle, Network, Node};
use kn_net_fluid::{Pipe, Valve};
use kn_units::CubicMetersPerSecondPascal;

use crate::Coupler;

/// The critical pressure ratio of an ideal nozzle in air (`γ` 1.4).
const NOZZLE: f64 = 0.528_3;

/// The hoses between two wagons.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Hose {
    pipe: Handle<Pipe>,
    vents: [Handle<Valve>; 2],
    parted: bool,
}

impl Hose {
    /// Hoses as `pipe`, a pipe of `net` between its two ends' nodes, with a shut vent at each end of sonic
    /// conductance `vent`, its open bore's, and the critical pressure ratio of an ideal nozzle in air,
    /// `(2 / (γ + 1))^(γ / (γ − 1))` = 0.528.
    #[must_use]
    pub fn new(net: &mut Network<f64>, pipe: Handle<Pipe>, ends: [Node; 2], vent: CubicMetersPerSecondPascal) -> Self {
        let mut shut = |node: Node| {
            let mut valve = Valve::new(node, Node::REFERENCE, vent, NOZZLE);
            valve.set_opening(0.0);
            net.add(valve)
        };
        let vents = [shut(ends[0]), shut(ends[1])];
        Self { pipe, vents, parted: false }
    }

    /// Pulls the hoses apart: the pipe cut through, both ends open. False where the network no longer holds them.
    pub fn part(&mut self, net: &mut Network<f64>) -> bool {
        self.parted = true;
        let Some(pipe) = net.get_mut(self.pipe) else { return false };
        pipe.set_severed(true);
        for vent in self.vents {
            let Some(valve) = net.get_mut(vent) else { return false };
            valve.set_opening(1.0);
        }
        true
    }

    /// Parts them once `coupler`'s knuckle has sheared; call after each step's coupler finish. False where the
    /// network no longer holds them.
    pub fn follow(&mut self, coupler: &Coupler, net: &mut Network<f64>) -> bool {
        if coupler.broken() && !self.parted { self.part(net) } else { true }
    }

    /// Whether they have parted.
    #[must_use]
    pub const fn parted(&self) -> bool {
        self.parted
    }
}
