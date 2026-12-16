use super::ImplicitIsland;
use kn_math::DVec3;

/// Scene A's crane alone, seed 20, on the linearly implicit network step, runs past its first fold at step 1476 (frame
/// 369) with no unconverged solve. Its counterbalance valves snap there: the step's solve converges only in short steps,
/// and the linear commit, which has no short steps of its own, once ran its Newton finish out of iterations (issue #99;
/// the fleet's three and F's four unconverged solves were this). The test took seed 16's crane, whose fold moved with each
/// change to the crane's whole run (step 1762, then 2257, then 3365) and left it when free joints were let reach a
/// micrometre past their stops (`kn-implicit`'s `STOP_SLOP`, decisions §85); of seeds 1 to 48, 37 fold within 5,000 steps,
/// all converged, and seed 20 folds earliest and most often.
#[test]
fn the_seed_20_crane_commits_its_fold_converged() {
    let Some(mut island) = ImplicitIsland::build(DVec3::ZERO, 1, 1, 20, 1) else {
        panic!("the crane did not build");
    };
    for _ in 0..1484 {
        island.step();
    }
    let c = &island.coupled;
    assert!(c.short_stepped > 0, "the fold at step 1476 was not reached");
    assert_eq!((c.failures, c.unconverged), (0, 0), "failed and unconverged solves");
}
