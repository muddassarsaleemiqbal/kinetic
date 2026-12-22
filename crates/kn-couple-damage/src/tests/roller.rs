//! A bearing that carries a spinning wheel: oiled it settles warm, dry it runs away and seizes with its life hardly begun.

use kn_math::DVec3;
use kn_physics::{BodyDesc, JointDesc, JointId, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{Meters, NewtonMeters, Newtons, Seconds};
use kn_wear::{Bearing, BearingStage};

use crate::WornBearing;

/// The bore, m, the wheel's radius and width, m, and its speed, rad/s.
const BORE: f64 = 0.02;
const WHEEL: [f64; 2] = [0.3, 0.09];
const SPIN: f64 = 300.0;

/// A 200 kg wheel on a post, spun at [`SPIN`] and left to run.
fn wheel(world: &mut World) -> JointId {
    let post = Shape::cuboid(DVec3::splat(0.1));
    let post = world.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::IDENTITY)).unwrap();
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * WHEEL[1]), radius: Meters::new(WHEEL[0]) };
    let desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::X * 0.2));
    let body = world.add_body(&BodyDesc { angular_velocity: DVec3::X * SPIN, ..desc }).unwrap();
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::X * 0.2, DVec3::ZERO, DVec3::X);
    world.add_joint(post, body, &hinge).unwrap()
}

/// Oiled, by hand: `½ · 0.0015 · 1.96 kN · 20 mm · 300 rad/s` = 8.8 W and a little for its film, over 320 W/(m² K) on
/// 14.6 cm² of seats: 19 K warmer in the end. Dry it drags six times that from the start, warms, thins what film it
/// has and seizes hot; its life has a long way to go.
#[test]
fn a_dry_bearing_runs_away_and_seizes_where_an_oiled_one_settles() {
    let run = |viscosity: f64, load: f64| {
        let mut world = World::new(Settings { step: Seconds::new(1.0 / 240.0), ..Settings::default() });
        let hinge = wheel(&mut world);
        let ball = Bearing::ball(Newtons::new(30e3), Newtons::new(1.3e3));
        let mut worn = WornBearing::new(hinge, ball, Meters::new(BORE), NewtonMeters::new(200.0));
        worn.viscosity = viscosity;
        let body = world.bodies().last().unwrap();
        let mut seized = None;
        for n in 0..240 * 240 {
            let at = world.pose(body).unwrap().position;
            world.apply_force(body, DVec3::NEG_Y * load, at);
            world.step();
            worn.step(&mut world);
            if worn.bearing.stage() == BearingStage::Seized {
                seized = Some(f64::from(n) / 240.0);
                break;
            }
        }
        let spin = world.velocity(body).unwrap().1.x;
        println!("κ {viscosity}: {:.1} K, seized {seized:?}, {spin:.0} rad/s", worn.temperature().value());
        (worn, seized, spin)
    };
    let (oiled, never, spin) = run(4.0, 0.0);
    let hand = 0.5 * 0.0015 * 1_960.0 * BORE * spin / (320.0 * core::f64::consts::PI * 0.4 * 2.9 * BORE * BORE);
    let warmer = oiled.temperature().value() - 293.15;
    println!("{warmer} against {hand}");
    assert!(never.is_none() && (warmer / hand - 1.0).abs() < 0.1, "{warmer} against {hand}");
    let (dry, seized, _) = run(0.05, 3_000.0);
    assert!(seized.is_some_and(|t| t > 5.0) && dry.temperature().value() > 453.0, "{seized:?}");
}

/// Its raceways spalling, a bearing's rings are loose: by hand, at 0.9 of its life, `0.1 + 0.5 · (0.9 − 0.8) / 0.2` = 0.35 mm
/// from side to side, so the wheel it carries hangs 0.175 mm under its shaft, and rocked up by twice its weight it stands
/// as far over it. A new one hangs true.
#[test]
fn a_spalled_bearing_rocks_and_a_new_one_does_not() {
    let rocks = |life: f64| {
        let mut world = World::new(Settings { step: Seconds::new(1.0 / 240.0), ..Settings::default() });
        let hinge = wheel(&mut world);
        let mut ball = Bearing::ball(Newtons::new(30e3), Newtons::new(1.3e3));
        let load = Newtons::new(2.0e3);
        ball.turn(life * ball.modified_life(load, 1.0, 0.6), load, 1.0, 0.6);
        let mut worn = WornBearing::new(hinge, ball, Meters::new(BORE), NewtonMeters::new(200.0));
        let body = world.bodies().last().unwrap();
        let weight = world.mass(body).unwrap().mass.value() * 9.81;
        [0.0, 2.0].map(|up| {
            for _ in 0..240 {
                let at = world.pose(body).unwrap().position;
                world.apply_force(body, DVec3::Y * up * weight, at);
                world.step();
                worn.step(&mut world);
            }
            world.pose(body).unwrap().position.y * 1e3
        })
    };
    let [down, up] = rocks(0.9);
    println!("spalled: {down:.4} mm down, {up:.4} mm up");
    assert!((down + 0.175).abs() < 0.01 && (up - 0.175).abs() < 0.01, "{down} {up}");
    let [down, up] = rocks(0.0);
    assert!(down.abs() < 0.01 && up.abs() < 0.01, "{down} {up}");
}
