//! A tyre's brake heating its disc: the heat the brake turned out over the last step, put into a node of a heat
//! network (`tyres-tracks-rail.md` §8.1, `kn-net-heat`'s lumped capacitance).
//!
//! A slipping brake turns the work of its torque against the hub's turn into heat, `P = |τ ω|` (the friction work of a
//! clutch or brake, Shigley, *Mechanical Engineering Design*, 9th ed., §16-11); held, its hub does not turn and it
//! makes none. The disc's heat capacity, its conduction to the hub and its cooling to the air are the network's: a
//! vehicle's builder joins the node to them.
//!
//! The disc warms the hub and the hub the rim, and the rim the tyre on it ([`RimHeat`]): a brake dragged down a long hill
//! raises its tyre's pressure, and past what its cords hold bursts it (`super::life`).

use kn_net_core::{Handle, Network, Node};
use kn_net_heat::HeatSource;
use kn_units::{Kelvin, Watts};

use super::{Around, Tyre};

/// A tyre's brake as a heat source at its disc's node.
#[derive(Clone, Copy, Debug)]
pub struct BrakeHeat {
    source: Handle<HeatSource>,
}

impl BrakeHeat {
    /// The brake of a tyre heating `disc`, a node of `net`.
    #[must_use]
    pub fn new(net: &mut Network<f64>, disc: Node) -> Self {
        Self { source: net.add(HeatSource::new(disc)) }
    }

    /// Puts in, for the network's coming step, the heat `tyre`'s brake made over its last step. False where the
    /// network no longer holds the source.
    pub fn feed(&self, net: &mut Network<f64>, tyre: &Tyre) -> bool {
        let Some(source) = net.get_mut(self.source) else { return false };
        source.power = tyre.brake_heat();
        true
    }
}

/// A living tyre on a rim that is a node of a heat network: the tyre feels the rim's heat, and takes from it.
#[derive(Clone, Copy, Debug)]
pub struct RimHeat {
    rim: Node,
    source: Handle<HeatSource>,
}

impl RimHeat {
    /// A tyre on `rim`, a node of `net`.
    #[must_use]
    pub fn new(net: &mut Network<f64>, rim: Node) -> Self {
        Self { rim, source: net.add(HeatSource::new(rim)) }
    }

    /// Before the network's coming step: tells `tyre` its rim's temperature, and takes from the rim what the tyre does.
    /// False where the network no longer holds it, or the tyre has no life of its own.
    pub fn exchange(&self, net: &mut Network<f64>, tyre: &mut Tyre) -> bool {
        let Some(life) = tyre.life_mut() else { return false };
        // A network not solved yet says nothing of its rim.
        if let Some(rim) = Kelvin::new(net.potential(self.rim)).filter(|t| t.value() > 0.0) {
            life.set_around(Around { rim, ..*life.around() });
        }
        let taken = life.from_rim();
        let Some(source) = net.get_mut(self.source) else { return false };
        source.power = Watts::new(-taken.value());
        true
    }
}
