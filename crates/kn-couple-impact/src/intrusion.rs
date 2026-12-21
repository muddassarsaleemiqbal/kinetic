//! What a crush zone strikes as it folds (`damage-wear-impacts.md` §8.2, IMP-06): a part that sits a depth behind the
//! zone's tip is struck once the zone has folded that far, and what it does then is a real element of its network,
//! with no health bar and no dice.
//!
//! - A cable pinched to the body: a switch from the cable's node to earth, open until struck, then closed, so the
//!   fault current is the network's own and blows whatever fuse feeds the cable by its time-current law.
//! - A punctured core (a radiator, a tank): a sharp-edged orifice from its node to the atmosphere, shut until struck,
//!   then opened to the hole's area, so the circuit's pressure falls and its liquid drains by the orifice law.

use kn_net_core::{Handle, Network, Node};
use kn_net_dc::Switch;
use kn_net_fluid::{Fluid, Orifice};
use kn_units::{CubicMetersPerSecond, SquareMeters};

use crate::zone::Zone;

/// What a struck part does.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub enum Struck {
    /// A cable pinched to earth.
    Pinch(Handle<Switch>),
    /// A core holed to the atmosphere.
    Puncture {
        /// Its leak.
        orifice: Handle<Orifice>,
        /// The hole's area.
        area: SquareMeters,
    },
}

/// A part a depth behind a crush zone's tip.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Intrusion {
    /// How far behind the tip it sits, m.
    pub depth: f64,
    /// What it does when struck.
    pub struck: Struck,
    /// Whether it has been struck.
    pub hit: bool,
}

impl Intrusion {
    /// A cable on `cable` at `depth`, with its pinch to earth, open, put in `net`.
    pub fn pinch(net: &mut Network<f64>, cable: Node, depth: f64) -> Self {
        let switch = net.add(Switch::new(cable, Node::REFERENCE));
        Self { depth, struck: Struck::Pinch(switch), hit: false }
    }

    /// A core on `core` at `depth`, holding `fluid`, that a strike holes by `area`; its leak, shut, put in `net`.
    pub fn puncture(net: &mut Network<f64>, core: Node, fluid: Fluid, area: SquareMeters, depth: f64) -> Self {
        let orifice = net.add(Orifice::new(core, Node::REFERENCE, SquareMeters::ZERO, fluid));
        Self { depth, struck: Struck::Puncture { orifice, area }, hit: false }
    }

    /// Strikes it in `net` if `zone` has folded to it. Gives whether it was struck now.
    pub fn check(&mut self, zone: &Zone, net: &mut Network<f64>) -> bool {
        self.reach(zone.crushed, net)
    }

    /// Strikes it in `net` if a zone has folded `folded` m, to it or past. Gives whether it was struck now.
    pub fn reach(&mut self, folded: f64, net: &mut Network<f64>) -> bool {
        if self.hit || folded < self.depth {
            return false;
        }
        self.hit = true;
        match self.struck {
            Struck::Pinch(switch) => {
                if let Some(s) = net.get_mut(switch) {
                    s.closed = true;
                }
            }
            Struck::Puncture { orifice, area } => {
                if let Some(o) = net.get_mut(orifice) {
                    o.set_area(area);
                }
            }
        }
        true
    }

    /// A punctured core's leak to the atmosphere at the last step; nothing for a pinch.
    #[must_use]
    pub fn leak(&self, net: &Network<f64>) -> CubicMetersPerSecond {
        match self.struck {
            Struck::Puncture { orifice, .. } => net.get(orifice).map_or(CubicMetersPerSecond::ZERO, Orifice::flow),
            Struck::Pinch(_) => CubicMetersPerSecond::ZERO,
        }
    }
}

#[cfg(test)]
mod tests;
