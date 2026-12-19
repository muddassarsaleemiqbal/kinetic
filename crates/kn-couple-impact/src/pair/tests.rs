//! Two bodies' zones struck together.

use kn_impact::{RateLaw, Tube};
use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals};

use super::Pair;
use crate::zone::{Stage, Zone};

/// A square tube of side `side` and wall `wall`, mm, `length` m long, flow stress 297.5 MPa.
fn stage(side: f64, wall: f64, length: f64) -> Stage {
    let tube = Tube::Box { a: Meters::new(side / 1e3), b: Meters::new(side / 1e3), wall: Meters::new(wall / 1e3) };
    Stage { tube, length: Meters::new(length), flow: Pascals::new(297.5e6) }
}

/// A 1500 kg follower at 15 m/s runs into a 1000 kg leader at rest, front box and rail into a weaker rear box, no
/// gravity. Their motion along the lane is the reduced mass's: ½ μ v² = ½ × 600 × 15² = 67.5 kJ is all the crash can
/// take, and the tubes' work, the stop's and the bodies' kinetic energy relative to their centre of mass add to it
/// within 1 %; momentum is kept to 1e-9; the weaker rear box folds first, and the two end at one speed, 9 m/s.
#[test]
fn a_follower_striking_a_leader_folds_the_weaker_zone_first_and_keeps_the_energy() {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let size = DVec3::new(4.0, 1.6, 1.4);
    let body = |mass: f64, x: f64, v: f64, world: &mut World| {
        let density = KilogramsPerCubicMeter::new(mass / (size.x * size.y * size.z));
        let mut desc =
            BodyDesc::dynamic(Shape::cuboid(size), Material { density, ..Material::STEEL }, Pose::at(DVec3::X * x));
        desc.velocity = DVec3::X * v;
        world.add_body(&desc).unwrap_or_else(|_| unreachable!())
    };
    let follower = body(1500.0, 0.0, 15.0, &mut world);
    let leader = body(1000.0, 5.5, 0.0, &mut world);
    let front =
        Zone::new(follower, DVec3::X * 2.6, vec![stage(80.0, 2.0, 0.4), stage(100.0, 3.0, 0.7)], RateLaw::MILD_STEEL);
    let rear = Zone::new(leader, DVec3::X * -2.6, vec![stage(70.0, 1.5, 0.3)], RateLaw::MILD_STEEL);
    let mut pair = Pair::new(front, rear, DVec3::X);
    let mut rear_first = None;
    for _ in 0..600 {
        pair.prepare(&mut world).unwrap_or_else(|_| unreachable!());
        world.step();
        pair.account(&world);
        if rear_first.is_none() && (pair.front.crushed > 0.0 || pair.rear.crushed > 0.0) {
            rear_first = Some(pair.rear.crushed > 0.0 && pair.front.crushed == 0.0);
        }
    }
    let v = |b| world.velocity(b).map_or(f64::NAN, |(v, _)| v.x);
    let (vf, vl) = (v(follower), v(leader));
    let momentum = 1500.0 * vf + 1000.0 * vl;
    assert!((momentum - 1500.0 * 15.0).abs() < 1e-9 * 22_500.0, "momentum {momentum}");
    assert!((vf - 9.0).abs() < 0.05 && (vl - 9.0).abs() < 0.05, "{vf} {vl}");
    let relative = 0.5 * 600.0 * (vf - vl) * (vf - vl);
    let sum = pair.crush_work + pair.stop_work + relative;
    assert!((sum / 67.5e3 - 1.0).abs() < 0.01, "{} + {} + {relative} against 67.5 kJ", pair.crush_work, pair.stop_work);
    assert_eq!(rear_first, Some(true));
    assert!(pair.rear.crushed > 0.0);
}
