use super::{Driver, ImplicitIsland};
use kn_math::DVec3;

/// Scene A's crane alone, on the linearly implicit network step, is jerked by its hook, 5 MN down for a tenth of a second
/// (500 t that fall into a slack rope), and its counterbalance valves snap 8 steps in with no unconverged solve (from 2.5 MN
/// on they snap for most jerks, but at 3 MN a change in the last bits of a power decides it): the
/// step's solve converges only in short steps, and the linear commit, which has no short steps of its own, once ran its
/// Newton finish out of iterations (issue #99; the fleet's three and F's four unconverged solves were this). The crane
/// folded by itself, 37 of seeds 1 to 48 within 5,000 steps, until its slides' dry friction and its pads were mended and
/// it stopped shaking (decisions §1314): none does now.
#[test]
fn a_jerked_crane_commits_its_fold_converged() {
    let mut island = ImplicitIsland::build(DVec3::ZERO, 1, 1, 1, 1).unwrap();
    let Driver::Crane { watch: (hook, _), .. } = island.driver else { panic!("not a crane") };
    for step in 0..1230 {
        if (1200..1224).contains(&step) {
            let at = island.solver.body_pose(hook).0;
            island.solver.apply_force(hook, DVec3::NEG_Y * 5e6, at);
        }
        island.step();
        assert!(step != 1200 || island.coupled.short_stepped == 0, "it folds by itself");
    }
    let c = &island.coupled;
    assert!(c.short_stepped > 0, "no fold");
    assert_eq!((c.failures, c.unconverged), (0, 0), "failed and unconverged solves");
}
