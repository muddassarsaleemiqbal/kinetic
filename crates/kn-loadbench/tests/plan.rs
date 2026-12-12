//! The thread plan reaches every pool a step may run on, and the stand-ins work their share of a core (the round 17
//! review, findings 3 and 7). Its own process: the global pool is made once.

use kn_loadbench::{Harness, Standin, classes, plan_pool, planned};
use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_platform_mac::Qos;
use std::time::Duration;

/// A world of `n` boxes standing apart on the ground.
fn boxes(n: u32) -> Option<World> {
    let mut w = World::new(Settings::default());
    let ground = Shape::cuboid(DVec3::new(2000.0, 1.0, 2000.0));
    w.add_body(&BodyDesc::fixed(ground, Material::CONCRETE, Pose::at(DVec3::NEG_Y * 0.5))).ok()?;
    for i in 0..n {
        let at = DVec3::new(f64::from(i % 100) * 2.0, 0.25, f64::from(i / 100) * 2.0);
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), Material::STEEL, Pose::at(at))).ok()?;
    }
    Some(w)
}

#[test]
fn every_pool_a_step_runs_on_has_the_plans_classes_and_the_stand_ins_their_share() {
    let made = plan_pool(3, 5).expect("the global pool was made already");
    let on_mac = cfg!(target_os = "macos");
    let plan = |n: usize| -> Vec<Option<Qos>> { (0..n).map(|i| on_mac.then(|| planned(i))).collect() };
    assert_eq!(made, plan(8));
    // A tiny world steps on the calling thread (user-interactive), a small one on the half pool, a large one on the
    // global pool: each as the plan has it.
    for (n, threads) in [(10, 1), (300, 4), (4_500, 8)] {
        let w = boxes(n).unwrap();
        let seen = w.on_step_pool(classes);
        assert_eq!(seen, plan(threads), "{n} boxes");
    }
    // A stand-in a tenth of a core, budgeted on its CPU time, works a tenth of a core to 5 %.
    let tenth = Standin {
        name: "tenth",
        qos: Qos::UserInitiated,
        busy: Duration::from_millis(2),
        period: Duration::from_millis(20),
    };
    let load = Harness::start(&[tenth]);
    std::thread::sleep(Duration::from_millis(600));
    let shares = load.finish();
    if on_mac {
        let worked = shares[0].worked.unwrap();
        assert!((worked / 0.1 - 1.0).abs() < 0.05, "worked {worked} of a core, set 0.1");
    }
}
