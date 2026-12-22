//! Each vehicle's electrics: a pickup's harness of scene B (a 12 V battery on its main fuse feeding 64 circuits of lamps,
//! diodes, relays and motors, each cable with its own heat), as its driver uses it. Scene B toggles a circuit every
//! step to load the solver; here each vehicle's driver puts one circuit on and another off a second, no two vehicles in one step.

use kn_net::dc::Switch;
use kn_net::{Handle, Node, Settings};

use crate::Stage;
use crate::rng::Rng;
use crate::scenes::pickups::harness;

/// Steps between a driver's presses, and between one vehicle's and the next's.
const PRESS: u64 = 240;
const APART: u64 = 24;
/// The circuits a driver goes through: one in this many past the last, so that each press is another circuit and every
/// one has its turn.
const STRIDE: u64 = 7;
/// How many circuits a driver has on at a time: some 50 A, which the 100 A main fuse bears. With all 64 on it blew within a minute.
const ON: u64 = 12;

/// One vehicle's harness: its network's number on the stage, its circuits' switches and the bus they hang off.
struct Wires {
    net: usize,
    switches: Vec<Handle<Switch>>,
    bus: Node,
}

/// The vehicles' harnesses on a stage.
pub(crate) struct Electrics(Vec<Wires>);

impl Electrics {
    /// `n` vehicles' harnesses on `stage`, each its own network, their circuits drawn from `seed`.
    pub(crate) fn add(stage: &mut Stage, n: usize, seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        Self(
            (0..n)
                .map(|_| {
                    let (network, switches, _, bus) = harness(&mut rng, &[], Settings::default());
                    stage.nets.push(network);
                    Wires { net: stage.nets.len() - 1, switches, bus }
                })
                .collect(),
        )
    }

    /// Each vehicle's network's number on the stage, and the bus to hang something more off.
    pub(crate) fn buses(&self) -> impl Iterator<Item = (usize, Node)> + '_ {
        self.0.iter().map(|w| (w.net, w.bus))
    }

    /// The switches pressed at step `step`: which one follows from the step alone, so there is nothing to save.
    pub(crate) fn press(&self, stage: &mut Stage, step: u64) {
        for (Wires { net, switches, .. }, k) in self.0.iter().zip(0u64..) {
            let since = step + APART * k;
            if !since.is_multiple_of(PRESS) {
                continue;
            }
            let n = u64::try_from(switches.len()).unwrap_or(1).max(1);
            let Some(network) = stage.nets.get_mut(*net) else { continue };
            let press = since / PRESS;
            // On with the next one, and off with the one that has been on longest.
            for (press, closed) in [(Some(press), true), (press.checked_sub(ON), false)] {
                let Some(press) = press else { continue };
                let pick = usize::try_from((press * STRIDE + k) % n).unwrap_or(0);
                if let Some(s) = switches.get(pick).and_then(|&s| network.net.get_mut(s)) {
                    s.closed = closed;
                }
            }
        }
    }
}
