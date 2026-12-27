use super::{Driver, FleetIsland, ImplicitIsland, ImplicitScene};
use crate::scene::Scene;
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

/// Scene F's fourteenth crane, the one that flew apart 73 s in while light parts of its sling were not steadied for the load they come
/// out with (decisions §1319 to §1551): run past that, its joints stay shut to half a millimetre, no part of it flies, and a step of its
/// last ten seconds takes no more passes than one of the first ten once its hook is down. So a long run costs what a short one does.
#[test]
fn a_crane_that_works_for_long_stays_whole_and_costs_the_same() {
    let mut island = ImplicitIsland::build(DVec3::new(90.0, 0.0, 60.0), 1, 14, 14, 1).unwrap();
    let mut passes = [0; 2];
    for step in 0_u32..18_000 {
        let before = island.solver.stats().factorisations;
        island.step();
        let took = island.solver.stats().factorisations - before;
        match step {
            2_400..4_800 => passes[0] += took,
            15_600.. => passes[1] += took,
            _ => {}
        }
        if step % 40 == 0 {
            let fastest =
                (0..island.shapes.len()).map(|b| island.solver.body_velocity(b).0.length()).fold(0.0, f64::max);
            let gap = island.solver.widest_gap();
            assert!(gap < 5e-4 && fastest < 8.0, "step {step}: {gap} m open, {fastest} m/s");
        }
    }
    assert!(passes[1] * 5 <= passes[0] * 6, "passes in ten seconds, first and last: {passes:?}");
}

/// A machine a part of which is nowhere is a fault, and takes no more time.
#[test]
fn a_machine_that_is_lost_is_counted_and_stands() {
    let mut scene = ImplicitScene::new(
        vec![FleetIsland::Implicit(Box::new(ImplicitIsland::build(DVec3::ZERO, 1, 1, 1, 1).unwrap()))],
        4,
    );
    let _ = scene.step_frame();
    assert_eq!(scene.metrics().faults[0], 0);
    let FleetIsland::Implicit(crane) = &mut scene.islands[0] else { panic!("not a crane") };
    let Driver::Crane { watch: (hook, _), .. } = crane.driver else { panic!("not a crane") };
    let at = crane.solver.body_pose(hook).0;
    crane.solver.apply_force(hook, DVec3::splat(f64::NAN), at);
    let _ = scene.step_frame();
    let FleetIsland::Implicit(crane) = &scene.islands[0] else { panic!("not a crane") };
    let steps = crane.solver.stats().steps;
    let _ = scene.step_frame();
    let FleetIsland::Implicit(crane) = &scene.islands[0] else { panic!("not a crane") };
    assert_eq!((scene.metrics().faults[0], crane.solver.stats().steps), (1, steps));
}

/// Scene A's crane settles on its struts and stands until it lifts at 4 s (decision §1670): by then it is stepped once a
/// frame. The valve opens slowly, and within a fifth of a second of its first oil it is stepped at every tick again. Its
/// hook is never farther from where it goes stepped at every tick all along than it goes in one frame.
#[test]
fn a_crane_that_stands_is_stepped_once_a_frame_until_it_lifts() {
    let made = || ImplicitScene::new(vec![FleetIsland::Implicit(Box::new(crane()))], 4);
    let run = |eased: bool| {
        let mut scene = made();
        scene.set_eased(eased);
        let mut seen = Vec::new();
        for _ in 0..270 {
            let was = island(&scene).solver.stats().steps;
            scene.step_frame();
            let imp = island(&scene);
            let Driver::Crane { watch: (hook, _), .. } = imp.driver else { panic!("not a crane") };
            seen.push((imp.solver.stats().steps - was, imp.solver.body_pose(hook).0));
        }
        seen
    };
    let (fine, eased) = rayon::join(|| run(false), || run(true));
    assert!(fine.iter().all(|f| f.0 == 4));
    assert!(eased[..12].iter().all(|f| f.0 == 4), "while it settles");
    assert!(eased[210..240].iter().all(|f| f.0 == 1), "while it stands: {:?}", &eased[210..240]);
    let woke = eased[240..].iter().position(|f| f.0 == 4).unwrap();
    let off = fine.iter().zip(&eased).map(|(a, b)| (a.1 - b.1).length()).fold(0.0, f64::max);
    let frame = fine.windows(2).skip(210).map(|w| (w[1].1 - w[0].1).length()).fold(0.0, f64::max);
    println!("off by {off:.6} m, a frame's travel {frame:.6} m, woken {woke} frames into the lift");
    assert!(woke <= 12, "woken {woke} frames into the lift");
    assert!(off < frame, "off by {off} m, farther than it goes in a frame, {frame} m");
}

fn crane() -> ImplicitIsland {
    ImplicitIsland::build(DVec3::ZERO, 1, 1, 1, 1).unwrap()
}

fn island(scene: &ImplicitScene) -> &ImplicitIsland {
    let Some(FleetIsland::Implicit(imp)) = scene.islands.first() else { panic!("no machine") };
    imp
}

/// Pulled down by its hook it wakes at once, whenever in its rest that is.
#[test]
fn a_pull_on_a_crane_at_ease_has_it_stepped_at_every_tick_from_the_next_frame() {
    let mut scene = ImplicitScene::new(vec![FleetIsland::Implicit(Box::new(crane()))], 4);
    for _ in 0..234 {
        scene.step_frame();
    }
    let steps = |scene: &mut ImplicitScene| {
        let was = island(scene).solver.stats().steps;
        scene.step_frame();
        island(scene).solver.stats().steps - was
    };
    assert_eq!(steps(&mut scene), 1);
    let Some(FleetIsland::Implicit(imp)) = scene.islands.first_mut() else { panic!("no machine") };
    let Driver::Crane { watch: (hook, _), .. } = imp.driver else { panic!("not a crane") };
    let at = imp.solver.body_pose(hook).0;
    imp.solver.apply_force(hook, DVec3::NEG_Y * 1e5, at);
    let _ = steps(&mut scene);
    assert_eq!(steps(&mut scene), 4);
}
