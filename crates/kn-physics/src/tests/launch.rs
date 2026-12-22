//! A machine set down moving, its wheels turning (`world/launch.rs`).

use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use super::joint_here;
use crate::{BodyDesc, JointKind, JointMotion, Material, Pose, Settings, Shape, World};

/// A cart with a wheel on each side and a slide, launched up a 10° grade at 20 m/s: every body moves with it, each wheel
/// turns at `v / R` about its own axle and the slide stands still, and out of gravity's reach a second later it has
/// gone 20 m along the grade with the wheels still turning so.
#[test]
fn a_launched_carts_wheels_roll_with_it() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut add =
        |shape, at, turned| w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, turned))).unwrap();
    let across = DQuat::from_rotation_arc(DVec3::Y, DVec3::Z);
    let frame = add(Shape::cuboid(DVec3::new(2.0, 0.2, 0.8)), DVec3::Y, DQuat::IDENTITY);
    let sides = [-0.7, 0.7].map(|z| DVec3::new(0.0, 1.0, z));
    let wheel = Shape::Cylinder { radius: Meters::new(0.3), half_length: Meters::new(0.1) };
    let wheels = sides.map(|at| add(wheel, at, across));
    let load = add(Shape::cuboid(DVec3::splat(0.3)), DVec3::new(0.0, 1.3, 0.0), DQuat::IDENTITY);
    let mut hubs = Vec::new();
    for (&b, at) in wheels.iter().zip(sides) {
        let d = joint_here(&w, JointKind::Hinge { limits: None }, frame, b, at, DVec3::Z);
        hubs.push(w.add_joint(frame, b, &d).unwrap());
    }
    let d = joint_here(&w, JointKind::Slider { limits: None }, frame, load, DVec3::new(0.0, 1.3, 0.0), DVec3::X);
    let slide = w.add_joint(frame, load, &d).unwrap();

    let grade = DQuat::from_rotation_z(10_f64.to_radians());
    let (start, way) = (Pose::new(DVec3::new(100.0, 8.0, 3.0), grade), grade * DVec3::X);
    let turn = DVec3::NEG_Z * (20.0 / 0.3);
    let turning: Vec<_> = hubs.iter().map(|&h| (h, turn)).chain([(slide, turn)]).collect();
    w.launch(frame, start, (way * 20.0, DVec3::ZERO), &turning).unwrap();
    for _ in 0..=1 {
        for &b in &wheels {
            let (v, spin) = w.velocity(b).unwrap();
            assert!((v - way * 20.0).length() < 1e-9 && (spin - turn).length() < 1e-9, "{v} m/s, {spin} rad/s");
        }
        assert!(matches!(w.joint_motion(slide), Some(JointMotion::Sliding { rate, .. }) if rate.value().abs() < 1e-9));
        for _ in 0..240 {
            w.step();
        }
    }
    let gone = w.pose(frame).unwrap().position - start.position;
    assert!((gone - way * 40.0).length() < 1e-6, "{gone}");
}
