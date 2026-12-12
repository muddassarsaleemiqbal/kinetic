//! Fuzzed failures kept as tests: each seed failed before its fix.

/// Issue #70: the coupled trials that missed their networks' tolerance were rigs on a 60 Hz world coupled at the
/// networks' 1/240 s. The ports read each step's mean rate over a quarter of the world's step, four times too fast,
/// and a light rotor on a stiff motor rang between the motor's lines, doubling its swing each step to 1e8 rad/s
/// (hidden from the speed check: a rotor spinning on its own axis has no speed). Each seed must now hold every
/// invariant.
#[test]
fn the_coupled_seeds_of_issue_70_hold() {
    for seed in [300_039, 300_067, 300_083, 300_107, 300_119, 300_135] {
        let outcome = super::run(seed, false);
        assert!(outcome.is_ok(), "seed {seed}: {:?}", outcome.err());
    }
}

/// A pile's 1.6 g foam box asleep under a heavy body that met it slower than any wake: with no impulse yet, the pair
/// joined no island, and the heavy body was solved against the sleeping box as against a wall, 5.6 kN of friction
/// kept on one point. Woken the next step with that as its warm start, the box left at 1,838 m/s.
#[test]
fn a_box_woken_under_a_body_solved_against_it_is_not_flung() {
    let outcome = super::run(301_389, false);
    assert!(outcome.is_ok(), "{:?}", outcome.err());
}

/// Piles that went to 1e14 m/s once the packed solver's relaxing pass swept each constraint until it settled (round
/// 15), and the three still flung after the round's guard (#85). 301553 was traced to one constraint's coarse step (`kn-constraint`,
/// `lone/solve/coarse.rs`): it solved the patch's normal rows as equalities on its three rigid modes, then clamped
/// each point at zero, and two contact points a few microns apart made one mode cost nearly nothing, so the step put
/// tens of newton-seconds on one point and as much below zero on its twin, which the clamp kept (seed 301553: a 10 t
/// block landing on a 0.14 kg box left it at 30 km/s). The step is now monotone: shortened to keep every impulse at or
/// above zero, it never raises the energy. That alone made all six hold, with the guard and without it (measured
/// before the sticking patch's twist was corrected). Each seed must hold every invariant, on its own.
fn pile_holds(seed: u64) {
    let outcome = super::run(seed, true);
    assert!(outcome.is_ok(), "seed {seed}: {:?}", outcome.err());
}

#[test]
fn pile_300173_holds() {
    pile_holds(300_173);
}

#[test]
fn pile_300417_holds() {
    pile_holds(300_417);
}

#[test]
fn pile_300449_holds() {
    pile_holds(300_449);
}

/// Thought in round 15 to be point-by-point sweeps pumping energy on a stack of very different masses (decisions §31).
#[test]
fn pile_300497_holds() {
    pile_holds(300_497);
}

/// Thought in round 15 to be the sticking patch's model of its spread (decisions §31; that fault is real, the round
/// 15 review's finding 2, fixed and tested on its own in `kn-constraint`).
#[test]
fn pile_300925_holds() {
    pile_holds(300_925);
}

#[test]
fn pile_301553_holds() {
    pile_holds(301_553);
}
