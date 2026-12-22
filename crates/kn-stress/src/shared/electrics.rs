//! Each vehicle's electrics: a pickup's harness of scene B (a 12 V battery on its main fuse feeding 64 circuits of lamps,
//! diodes, relays and motors, each cable with its own heat), as its driver uses it. Scene B toggles a circuit every
//! step to load the solver; here each vehicle's driver presses one switch a second, no two vehicles in one step.

use kn_net::dc::Switch;
use kn_net::{Handle, Settings};

use crate::Stage;
use crate::rng::Rng;
use crate::scenes::pickups::harness;

/// Steps between a driver's presses, and between one vehicle's and the next's.
const PRESS: u64 = 240;
const APART: u64 = 24;
/// The circuits a driver goes through: one in this many past the last, so that each press is another circuit and every
/// one has its turn.
const STRIDE: u64 = 7;

/// The vehicles' harnesses on a stage: each one's network and its circuits' switches.
pub(super) struct Electrics(Vec<(usize, Vec<Handle<Switch>>)>);

impl Electrics {
    /// `n` vehicles' harnesses on `stage`, each its own network, their circuits drawn from `seed`.
    pub(super) fn add(stage: &mut Stage, n: usize, seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        Self(
            (0..n)
                .map(|_| {
                    let (network, switches, _) = harness(&mut rng, &[], Settings::default());
                    stage.nets.push(network);
                    (stage.nets.len() - 1, switches)
                })
                .collect(),
        )
    }

    /// The switches pressed at step `step`: which one follows from the step alone, so there is nothing to save.
    pub(super) fn press(&self, stage: &mut Stage, step: u64) {
        for ((net, switches), k) in self.0.iter().zip(0u64..) {
            let since = step + APART * k;
            if !since.is_multiple_of(PRESS) {
                continue;
            }
            let n = u64::try_from(switches.len()).unwrap_or(1).max(1);
            let pick = usize::try_from((since / PRESS * STRIDE + k) % n).unwrap_or(0);
            let Some(network) = stage.nets.get_mut(*net) else { continue };
            if let Some(s) = switches.get(pick).and_then(|&s| network.net.get_mut(s)) {
                s.closed = !s.closed;
            }
        }
    }
}
