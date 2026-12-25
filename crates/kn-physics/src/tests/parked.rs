//! A machine and a stack parked, asleep and woken (`lod-mechanical.md` §6 and §9, LOD-05).

use kn_math::DVec3;

use super::{ground, lock::Crane};
use crate::{BodyDesc, Material, Pose, Settings, Shape, World};

/// LOD-05: a 40 t crane, its boom raised and every joint held by friction, and a hundred wooden crates, five by five
/// and four high, are parked on a 15° slope (the ground kept level and gravity leaned by it). They come to rest within
/// two seconds and sleep a minute without moving at all. Everything woken at once and the crane tugged down the slope
/// with 10 kN, no joint's load is over 0.3 % off what it carried as it fell asleep, from the first step on (the design
/// asks for 1 %; the crane reads 0.23 % with or without the crates beside it, and read under 0.1 % only while their weight on one
/// another split its steps too, §1611), nothing moves 0.5 mm, and the slew ring still carries its upper works' 10.24 t.
#[test]
fn a_parked_crane_and_a_stack_sleep_without_drift_and_wake_without_a_jolt() {
    let slope = 15_f64.to_radians();
    let down = DVec3::new(-slope.sin(), -slope.cos(), 0.0) * 9.806_65;
    let mut w = World::new(Settings { gravity: down, ..Settings::default() });
    ground(&mut w);
    let crane = Crane::new(&mut w, DVec3::ZERO, DVec3::ZERO);
    let (mut parts, mut put) = (crane.bodies.clone(), Vec::new());
    let shape = Shape::cuboid(DVec3::new(0.6, 0.4, 0.6));
    for k in 0..100_u32 {
        let [x, y, z] = [k % 5, k / 25, k / 5 % 5].map(f64::from);
        let at = Pose::at(DVec3::new(6.0 + 0.62 * x, 0.2 + 0.4 * y, 0.62 * z));
        let b = w.add_body(&BodyDesc::dynamic(shape, Material::WOOD, at)).unwrap();
        put.push((b, at.position));
        parts.push(b);
    }
    let mut steps = 0;
    while !parts.iter().all(|&b| w.is_asleep(b)) {
        w.step();
        steps += 1;
        assert!(steps < 480, "not asleep after 2 s");
    }
    super::stands(&w, &put, 0.02);
    let places: Vec<Pose> = parts.iter().map(|&b| w.pose(b).unwrap()).collect();
    let loads = |w: &World| crane.joints.iter().map(|&j| w.joint_load(j).unwrap()).collect::<Vec<_>>();
    let held = loads(&w);
    assert!((held[0].force.length() - 10_240.0 * 9.806_65).abs() < 200.0, "the slew carries {} N", held[0].force);

    for _ in 0..60 * 240 {
        w.step();
    }
    assert!(parts.iter().zip(&places).all(|(&b, &p)| w.pose(b) == Some(p)), "something moved asleep");

    let hitch = w.pose(crane.bodies[0]).unwrap().transform_point(DVec3::X * 3.0);
    for step in 0..48 {
        w.apply_force(crane.bodies[0], DVec3::NEG_X * 1e4, hitch);
        for &b in &parts {
            w.wake(b);
        }
        w.step();
        for (now, was) in loads(&w).iter().zip(&held) {
            let off = ((now.force - was.force).length() / was.force.length())
                .max((now.moment - was.moment).length() / was.moment.length());
            assert!(off < 3e-3, "step {step}: {now:?} against {was:?}");
        }
    }
    for (&b, p) in parts.iter().zip(&places) {
        let moved = (w.pose(b).unwrap().position - p.position).length();
        assert!(moved < 5e-4, "woken, it moved {moved} m");
    }
}
