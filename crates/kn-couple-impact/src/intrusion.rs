//! What a crush zone strikes as it folds (`damage-wear-impacts.md` §8.2, IMP-06): a part that sits a depth behind the
//! zone's tip is struck once the zone has folded that far, and what it does then is a real element of its network,
//! with no health bar and no dice.
//!
//! - A cable pinched to the body: a switch from the cable's node to earth, open until struck, then closed, so the
//!   fault current is the network's own and blows whatever fuse feeds the cable by its time-current law.
//! - A punctured core (a radiator, a tank): a sharp-edged orifice from its node to the atmosphere, shut until struck,
//!   then opened to the hole's area, so the circuit's pressure falls and its liquid drains by the orifice law.
//! - A hose squashed ([`squashed`]): its bore, an orifice in its line, narrows as the zone comes on, shuts once it is flat, and once the zone
//!   has gone right through it, it is cut and runs out of its whole bore.
//! - A cable drawn out with the part it goes to: its copper bears [`BREAKS`] of stretch and then breaks clean, a switch that opens.

use kn_net_core::{Handle, Network, Node};
use kn_net_dc::Switch;
use kn_net_fluid::{Fluid, Orifice};
use kn_units::{CubicMetersPerSecond, SquareMeters};

use crate::zone::Zone;

/// How flat a hose is pressed, over its outside, before its bore narrows, and when the bore is shut: its wall and its cords give first
/// (`damage-wear-impacts.md` §6.2's 0.4 of its outside; the other an **estimate**, for a wall of a tenth).
const NARROWS: f64 = 0.4;
const FLAT: f64 = 0.8;
/// How far annealed copper stretches before it breaks (`damage-wear-impacts.md` §6.2).
pub const BREAKS: f64 = 0.15;

/// The share of a hose's bore left when it is pressed `by` of its outside, 0 round to 1 pressed right through, and whether that has cut it.
/// Its bore's rim keeps its length as it flattens, so a gap `x` of what it was leaves `x (2 − x)` of its area, near enough (exact at both ends;
/// an oval's within 4 % between).
#[must_use]
pub fn squashed(by: f64) -> (f64, bool) {
    let gap = ((FLAT - by) / (FLAT - NARROWS)).clamp(0.0, 1.0);
    (gap * (2.0 - gap), by >= 1.0)
}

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
    /// A hose squashed flat and at last cut.
    Squash {
        /// Its bore, in its line.
        line: Handle<Orifice>,
        /// What runs out of it once cut.
        leak: Handle<Orifice>,
        /// Its bore's area, whole.
        bore: SquareMeters,
        /// Its outside, m.
        outside: f64,
    },
    /// A cable drawn out from where it was slack.
    Stretch {
        /// Its conductor.
        conductor: Handle<Switch>,
        /// The length that takes the stretch, m.
        length: f64,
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

    /// A hose of `outside`, m, and `bore` at `depth`, squashed between a zone and what stands behind it: `ends`, the nodes it runs between, `fluid`
    /// in it. Its bore and its leak, shut, are put in `net`.
    pub fn squash(
        net: &mut Network<f64>,
        ends: (Node, Node),
        fluid: Fluid,
        (bore, outside): (SquareMeters, f64),
        depth: f64,
    ) -> Self {
        let line = net.add(Orifice::new(ends.0, ends.1, bore, fluid));
        let leak = net.add(Orifice::new(ends.0, Node::REFERENCE, SquareMeters::ZERO, fluid));
        Self { depth, struck: Struck::Squash { line, leak, bore, outside }, hit: false }
    }

    /// A cable between `ends` whose slack is taken up at `depth`, and whose `length`, m, is drawn out from there on; its conductor is put in `net`.
    pub fn stretch(net: &mut Network<f64>, ends: (Node, Node), length: f64, depth: f64) -> Self {
        let mut whole = Switch::new(ends.0, ends.1);
        whole.closed = true;
        let conductor = net.add(whole);
        Self { depth, struck: Struck::Stretch { conductor, length }, hit: false }
    }

    /// Strikes it in `net` if `zone` has folded to it. Gives whether it was struck now.
    pub fn check(&mut self, zone: &Zone, net: &mut Network<f64>) -> bool {
        self.reach(zone.crushed, net)
    }

    /// Strikes it in `net` if a zone has folded `folded` m, to it or past, and goes on with one that gives little by little. Gives whether it was
    /// struck now.
    pub fn reach(&mut self, folded: f64, net: &mut Network<f64>) -> bool {
        let past = folded - self.depth;
        let first = !self.hit && past >= 0.0;
        self.hit |= first;
        let by_degrees = matches!(self.struck, Struck::Squash { .. } | Struck::Stretch { .. });
        if !(first || self.hit && by_degrees) {
            return false;
        }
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
            Struck::Squash { line, leak, bore, outside } => {
                let (left, cut) = squashed(past / outside);
                if let Some(o) = net.get_mut(line) {
                    o.set_area(bore * left);
                }
                if let Some(o) = net.get_mut(leak).filter(|_| cut) {
                    o.set_area(bore);
                }
            }
            Struck::Stretch { conductor, length } => {
                if let Some(s) = net.get_mut(conductor) {
                    s.closed &= past < BREAKS * length;
                }
            }
        }
        first
    }

    /// A punctured core's or a cut hose's leak to the atmosphere at the last step; nothing for a cable.
    #[must_use]
    pub fn leak(&self, net: &Network<f64>) -> CubicMetersPerSecond {
        match self.struck {
            Struck::Puncture { orifice, .. } | Struck::Squash { leak: orifice, .. } => {
                net.get(orifice).map_or(CubicMetersPerSecond::ZERO, Orifice::flow)
            }
            Struck::Pinch(_) | Struck::Stretch { .. } => CubicMetersPerSecond::ZERO,
        }
    }
}

#[cfg(test)]
mod tests;
