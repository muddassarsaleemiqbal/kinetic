//! Conservation at every node, and determinism.

use super::hydraulic::{circuit, step};

/// Every node's flows sum to zero within its domain's tolerance (1e-10 m³/s here, 6 µL/min) at every step's solve
/// and every commit through a hydraulic cycle at 240 steps a second: extend to the stop, relieve, then retract
/// with the load overrunning (the rod end cavitates).
#[test]
fn flows_are_conserved_at_every_node() {
    let mut c = circuit();
    let mut state = (0.0, 0.0);
    for k in 0..1600 {
        c.net.get_mut(c.valve).unwrap().command = if k < 1200 { 1.0 } else { -1.0 };
        state = step(&mut c, 200.0, 2_000.0, state, 0.5);
        let r = c.net.report();
        assert!(r.converged && r.residual <= 1.0, "step {k}: {r:?}");
        assert!(c.net.imbalance() <= 1.0, "step {k}: imbalance {}", c.net.imbalance());
    }
}

/// Two runs of the same cycle are bit-identical.
#[test]
fn two_runs_are_bit_identical() {
    let run = || {
        let mut c = circuit();
        let mut state = (0.0, 0.0);
        let mut trace = Vec::new();
        for k in 0..960 {
            c.net.get_mut(c.valve).unwrap().command = if k < 600 { 1.0 } else { -1.0 };
            state = step(&mut c, 200.0, 2_000.0, state, 0.5);
            trace.push(state.0.to_bits());
            trace.push(c.net.get(c.pump).unwrap().rise().value().to_bits());
        }
        trace
    };
    assert_eq!(run(), run());
}
