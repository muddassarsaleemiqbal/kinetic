//! The exact-latency gates, at a size the test run affords (the full runs: example `latency`, decisions §36).

/// Scene D over 250 steps, two faults and their trips: the same breakers open and close on the same steps with
/// exact latency, every element carries within twice what the unchanged core's own second solve of a step corrects,
/// every element's committed readouts agree within twice the same second solve's correction of them, parts are skipped,
/// and the latency check finds none changed.
#[test]
fn exact_latency_keeps_the_grids_trips_and_readings() {
    let g = super::grid(1, 250);
    assert_eq!(g.breakers_differ, None, "{g:?}");
    assert_eq!(g.trips[0], g.trips[1], "{g:?}");
    assert!(g.trips[0] > 0, "no trip to compare: {g:?}");
    assert!(g.worst.0 <= 2.0 * g.own.0.max(g.correction), "{g:?}");
    assert!(g.skipped > 0 && g.misses == 0, "{g:?}");
    assert!(g.states.0 <= 2.0 * g.own_states.0, "{g:?}");
}

/// Twenty random circuits, 240 steps each: each fails in both runs or in neither, every element carries the same
/// within 1e-9 A and keeps the same readouts within 1e-9 of their size, and the latency check finds no part changed.
#[test]
fn exact_latency_keeps_random_circuits() {
    let f = super::circuits(200_000, 20, 240);
    assert!(f.disagree.is_empty(), "{f:?}");
    assert!(f.worst.0 < 1e-9, "{f:?}");
    assert_eq!(f.misses, 0, "{f:?}");
    assert!(f.states.0 < 1e-9, "{f:?}");
}

/// Scene C over 240 steps: with exact latency every node's potential, every element's flows and its committed state
/// are the same bit for bit as without, step by step.
#[test]
fn exact_latency_leaves_the_harness_bit_for_bit() {
    assert_eq!(super::harness(1, 240).0, None);
}

/// Scene E over 480 steps, its valves shifting from 2 s: with exact latency and its check on, every element carries
/// and keeps the same, bit for bit, as without, and no part is found changed unseen. Every group draws on the one tank,
/// whose contents change every step, so no part is ever skipped (`Network::move_stores`): this gate checks the path
/// where latency must give way, and that it does (the round 21 review, finding 9). A part skipped on a store is checked
/// by `kn-net-fluid`'s `tests/latency.rs` (two parts at rest on one tank). So latency gives nothing to a hydraulic
/// circuit on a shared tank while oil moves, a working machine's normal state (§38).
#[test]
fn exact_latency_gives_way_on_a_working_tank() {
    let g = super::hydraulics(1, 480);
    assert_eq!((g.worst.0, g.states.0, g.misses, g.skipped), (0.0, 0.0, 0, 0), "{g:?}");
}

/// The scheduled contact search finds what a full one does on scene A, its crane warmed and working (120 steps): every
/// contact, sleep decision and the state hash agree at every step, and searches are made on the schedule. Piles are
/// `kn-physics`'s `tests/active.rs`; scenes G and H's full runs are the example `detect` (decisions §37).
#[test]
fn the_scheduled_search_finds_what_a_full_one_does() {
    let (differ, scheduled) = super::detection(crate::Kind::Machine, 1, 120);
    assert_eq!(differ, None);
    assert!(scheduled > 0, "no search was made on the schedule");
}

/// Scene C over 240 steps by the radial path and by the general solver alone, each committing its own answers (the
/// DC harness spike's audit, decisions §40): every electric node within 0.12 µV and every element's current within
/// 1 µA at every step, every fuse and relay event the same, the general solver accepting each radial answer, and
/// every part's every solve by the radial path.
#[test]
fn the_radial_path_solves_the_harness_as_the_general_solver_does() {
    let g = super::radial_harness(1, 240);
    assert!(g.volts.0 <= 0.12e-6 && g.amps.0 <= 1e-6, "{g:?}");
    assert_eq!(g.events, None, "{g:?}");
    assert!(g.blown[0] > 0 && g.blown[0] == g.blown[1], "{g:?}");
    assert!(g.radial.0 == 44 * 240 && g.radial.1 == 0, "{g:?}");
    assert!(g.imbalance[1] <= 1.0, "{g:?}");
}

/// Random radial circuits (1 µΩ to 1 GΩ, rectifiers both ways, relays, batteries anywhere) and the fuzzer's own, 12
/// each over 240 steps, by the radial path and by the general solver: every run converges in both or fails in both,
/// every fuse and relay event is the same, and the general solver accepts the radial run's answers at least as often
/// as its own (its own linear parts' refinements take their step unchecked, so it does not accept all of its own). On
/// such circuits a cluster of nodes joined by microhms and held by kilohms or more is only defined to the rounding of
/// its stiff branches over its conductance out (a 10 µV cluster carrying 4 nA, a 2.9 kA contact differing by 2e-9 of
/// its current), so potentials and currents are not compared there.
#[test]
fn the_radial_path_solves_random_circuits_as_the_general_solver_does() {
    for radial_draw in [true, false] {
        let g = super::radial_circuits(200_000, 12, 240, radial_draw);
        assert!(g.failed.is_empty(), "{g:?}");
        assert_eq!(g.events, None, "{g:?}");
        assert!(g.rejected[1] <= g.rejected[0], "{g:?}");
        assert!(g.radial.0 > 0 && g.imbalance[1] <= 1.0, "{g:?}");
    }
}

/// Scene B's pickup harness over 240 steps (issue #100): with exact latency every node's potential, every element's
/// flows and its committed state and every body are the same bit for bit as without, step by step, and the latency
/// check finds no part changed. (The rig toggles a circuit on its one bus every step, so latency skips nothing here;
/// the scene's state hash differs with latency only because the network's state then carries latency's bookkeeping.)
#[test]
fn exact_latency_leaves_the_pickup_harness_bit_for_bit() {
    let g = super::pickup(240);
    assert_eq!(g.steps, 240, "{g:?}");
    assert_eq!(g.first, None, "{g:?}");
    assert_eq!(g.bodies, None, "{g:?}");
    assert_eq!(g.misses, 0, "{g:?}");
}
