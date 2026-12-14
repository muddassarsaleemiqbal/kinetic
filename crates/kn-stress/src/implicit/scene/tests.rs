use super::ImplicitIsland;
use kn_math::DVec3;

/// Scene A's crane alone, seed 16, on the linearly implicit network step, runs past its fold at step 1762 (frame 440)
/// with no unconverged solve. Its counterbalance valves snap there: the step's solve converged only in short steps,
/// and the linear commit, which had no short steps of its own, ran its Newton finish out of iterations (issue #99; the
/// fleet's three and F's four unconverged solves were this).
#[test]
fn the_seed_16_crane_commits_its_fold_converged() {
    let Some(mut island) = ImplicitIsland::build(DVec3::ZERO, 1, 1, 16, 1) else {
        panic!("the crane did not build");
    };
    for _ in 0..1770 {
        island.step();
    }
    let c = &island.coupled;
    assert!(c.short_stepped > 0, "the fold at step 1762 was not reached");
    assert_eq!((c.failures, c.unconverged), (0, 0), "failed and unconverged solves");
}
