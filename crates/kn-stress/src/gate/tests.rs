//! The exact-latency gates, at a size the test run affords (the full runs: example `latency`, decisions §36).

/// Scene D over 250 steps, two faults and their trips: the same breakers open and close on the same steps with
/// exact latency, every element carries within twice what the unchanged core's own second solve of a step corrects,
/// parts are skipped, and the latency check finds none changed.
#[test]
fn exact_latency_keeps_the_grids_trips_and_readings() {
    let g = super::grid(1, 250);
    assert_eq!(g.breakers_differ, None, "{g:?}");
    assert_eq!(g.trips[0], g.trips[1], "{g:?}");
    assert!(g.trips[0] > 0, "no trip to compare: {g:?}");
    assert!(g.worst.0 <= 2.0 * g.own.0.max(g.correction), "{g:?}");
    assert!(g.skipped > 0 && g.misses == 0, "{g:?}");
}

/// Twenty random circuits, 240 steps each: each fails in both runs or in neither, every element carries the same
/// within 1e-9 A, and the latency check finds no part changed.
#[test]
fn exact_latency_keeps_random_circuits() {
    let f = super::circuits(200_000, 20, 240);
    assert!(f.disagree.is_empty(), "{f:?}");
    assert!(f.worst.0 < 1e-9, "{f:?}");
    assert_eq!(f.misses, 0, "{f:?}");
}

/// Scene C over 240 steps: with exact latency every node's potential and every element's flows are the same bit for
/// bit as without, step by step.
#[test]
fn exact_latency_leaves_the_harness_bit_for_bit() {
    assert_eq!(super::harness(1, 240).0, None);
}
