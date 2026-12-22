//! The dozer's drive on a stand: its hull still, a brake on each sprocket.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, ExternalKind, JointDesc, JointId, JointKind, Material, Pose, RowSide, Settings, Shape, World,
};

use super::{Hydro, Hydrostat, turning};

/// The drive asked to turn both sprockets ahead at `rate` rad/s against `load` N m each: its reading over the last 2 s of
/// 10 and the sprockets' rate ahead, averaged.
fn stand(load: f64, rate: f64) -> (Hydro, f64) {
    let mut world = World::new(Settings::default());
    let hull = BodyDesc::fixed(Shape::cuboid(DVec3::splat(2.0)), Material::STEEL, Pose::IDENTITY);
    let hull = world.add_body(&hull).unwrap();
    world.set_group(hull, 1);
    let hubs: Vec<JointId> = [-1.4, 1.4]
        .map(|z| {
            let at = DVec3::new(-1.5, 0.0, z);
            let shape = Shape::cuboid(DVec3::new(0.8, 0.8, 0.2));
            let sprocket = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, DQuat::IDENTITY));
            let sprocket = world.add_body(&sprocket).unwrap();
            world.set_group(sprocket, 1);
            let hinge = JointDesc::new(JointKind::Hinge { limits: None }, at, DVec3::ZERO, DVec3::Z);
            let hub = world.add_joint(hull, sprocket, &hinge).unwrap();
            let side = [RowSide::Joint { joint: hub, j: DVec3::X }];
            world.add_external_row(&side, ExternalKind::Bounded { cap: load, slope: 0.0, rate: 0.0 }).unwrap();
            hub
        })
        .to_vec();
    let mut drive = Hydrostat::new(&mut world, (hull, 1), &hubs, &[]).unwrap();
    let h = world.settings().step.value();
    let (mut mean, mut turned) = (Hydro::default(), 0.0);
    for step in 0..2400 {
        drive.before(&mut world, ([-rate; 2], 0.0), h);
        world.step();
        drive.after(&world, h);
        if step >= 1920 {
            let r = drive.read(&world);
            mean.engine.0 += r.engine.0 / 480.0;
            mean.engine.1 += r.engine.1 / 480.0;
            mean.taken += r.taken / 480.0;
            mean.bar[0] += r.bar[0] / 480.0;
            mean.torque[0] += r.torque[0] / 480.0;
            mean.stroke[0] += r.stroke[0] / 480.0;
            mean.unsolved = r.unsolved;
            turned -= turning(&world, hubs[0]).1 / 480.0;
        }
    }
    (mean, turned)
}

/// Asked for 2 rad/s against 15 kN m, by hand: the motor's oil stands `T / (η D)` = 15e3 / (0.9 × 1.852e-3) = 90.0 bar
/// over its return; the pumps take `Σ s D Δp / η` and the charge pump's from the engine, which gives just that; and the
/// sprocket turns at the pump's flow less what leaks at 90 bar (4 % each of the pump's rated flow past pump and motor at
/// 420 bar, and the drain), 1.86 rad/s. Asked for 4 rad/s against twice that, past its engine's power, it gives way: the
/// engine lugs and holds, and still pulls its 30 kN m.
#[test]
fn a_hydrostatic_drive_balances_on_its_stand() {
    let (r, rate) = stand(15e3, 2.0);
    assert!((r.torque[0] / 15e3 - 1.0).abs() < 1e-3 && (r.bar[0] - 90.0).abs() < 0.1, "{r:?}");
    let pump = 330e-6 / core::f64::consts::TAU;
    let taken = 2.0 * r.stroke[0] * pump * 90.0e5 / 0.92 + 80e-6 / core::f64::consts::TAU * 25e5 / 0.88;
    assert!((r.taken / taken - 1.0).abs() < 0.02, "takes {} N m, {taken} by hand", r.taken);
    assert!((r.engine.1 / r.taken - 1.0).abs() < 0.01, "the engine gives {r:?}");
    let leaks = 0.04 * (1.0 + 1.0 / 0.96) * pump * super::RATED * 90.0 / 420.0
        + 0.1 * (80.0 / 330.0) * pump * super::RATED * 115.0 / 420.0;
    let hand = (r.stroke[0] * pump * r.engine.0 - leaks) / super::MOTOR;
    assert!((rate / hand - 1.0).abs() < 0.01, "turns at {rate} rad/s, {hand} by hand");
    let (r, rate) = stand(30e3, 4.0);
    assert!((r.torque[0] / 30e3 - 1.0).abs() < 1e-2 && rate > 2.0 && rate < 3.5, "{r:?} at {rate} rad/s");
    assert!(r.engine.0 > 0.75 * super::RATED && r.engine.0 < 0.95 * super::RATED && r.unsolved == 0, "{r:?}");
}
