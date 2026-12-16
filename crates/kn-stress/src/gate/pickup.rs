//! Scene B's pickup harness with exact latency and without (issue #100): one rig, its bodies stepped by `kn-implicit`
//! and its harness by the networks, side by side, step by step. Latency is documented as exact (`kn-net-core`,
//! `network/latency.rs`): a part it skips must leave every potential, every element's flows and every committed state
//! as a solve would, bit for bit, and so the bodies the harness's motors drive.

use kn_net::{Network, Settings};

use super::{flows, states};
use crate::implicit::scene::ImplicitIsland;

/// The pickup rig with exact latency against without, over a run.
#[derive(Clone, Debug, Default)]
pub struct PickupGate {
    /// Steps compared.
    pub steps: u64,
    /// The first step at which the two differed, if one did, and the first element that differed there (`None` when
    /// only a node's potential did).
    pub first: Option<(u64, Option<usize>)>,
    /// The first step at which the bodies' poses or velocities differed, if one did.
    pub bodies: Option<u64>,
    /// That element's committed state at that step, without latency and with.
    pub state: Option<(String, String)>,
    /// Part-steps the run with latency skipped.
    pub skipped: u64,
    /// Parts the latency check found changed when they were to be skipped.
    pub misses: u64,
}

/// Rig 0 of scene B at scale 1, `steps` steps, with exact latency (its check on) and without.
#[must_use]
pub fn pickup(steps: u64) -> PickupGate {
    let build = |latency| {
        let net = Settings { latency, check: true, ..Settings::default() };
        ImplicitIsland::build_pickup_with(0, (1, 1, 14.0), net)
    };
    let (Some(mut off), Some(mut on)) = (build(false), build(true)) else { return PickupGate::default() };
    let mut gate = PickupGate::default();
    let mut buffers = [(Vec::new(), Vec::new()), (Vec::new(), Vec::new())];
    for step in 0..steps {
        off.step_once();
        on.step_once();
        gate.steps += 1;
        let (a, b) = (&off.coupled().net, &on.coupled().net);
        gate.skipped += u64::try_from(b.skipped_parts()).unwrap_or(0);
        gate.misses = b.latency_misses();
        if gate.bodies.is_none() && off.bodies_hash() != on.bodies_hash() {
            gate.bodies = Some(step);
        }
        if let Some(first) = differ(a, b, &mut buffers) {
            gate.first = Some((step, first));
            gate.state = first
                .map(|i| (buffers[0].1.get(i).cloned(), buffers[1].1.get(i).cloned()))
                .and_then(|(x, y)| Some((x?, y?)));
            break;
        }
    }
    gate
}

/// Whether two networks differ: `Some(Some(i))` at element `i` (its flows or its committed state), `Some(None)` at a
/// node's potential alone.
fn differ(
    a: &Network<f64>,
    b: &Network<f64>,
    buffers: &mut [(Vec<Vec<f64>>, Vec<String>); 2],
) -> Option<Option<usize>> {
    let [x, y] = buffers;
    flows(a, &mut x.0);
    flows(b, &mut y.0);
    states(a, &mut x.1);
    states(b, &mut y.1);
    let same =
        |p: &Vec<f64>, q: &Vec<f64>| p.len() == q.len() && p.iter().zip(q).all(|(u, v)| u.to_bits() == v.to_bits());
    let element = (0..x.0.len().max(y.0.len()))
        .find(|&i| !(x.0.get(i).zip(y.0.get(i)).is_some_and(|(p, q)| same(p, q)) && x.1.get(i) == y.1.get(i)));
    if element.is_some() {
        return Some(element);
    }
    let potentials = a.nodes().all(|n| a.potential(n).to_bits() == b.potential(n).to_bits());
    (!potentials).then_some(None)
}
