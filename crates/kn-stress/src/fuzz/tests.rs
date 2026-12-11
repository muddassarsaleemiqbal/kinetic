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
