//! A contact's two friction rows solved together on the Coulomb disk (the round 12 review, finding 4).

use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use super::{ground, joint_here};
use crate::{BodyDesc, JointKind, JointMotion, Material, Pose, Shape, World};

/// A 0.2 m steel wheel (0.1 m thick, 98.6 kg) spinning at 20 rad/s on a light aluminium arm hinged about a level
/// axis to a post, the arm holding the wheel's rim on the ground: a brake, the whole rig turned `yaw` about the
/// vertical. Unturned, its contact's first friction direction (−z) is one the hinges forbid, its second (−x) the
/// wheel's spin. Returns the world and the wheel's hinge.
fn braked_wheel(yaw: f64) -> (World, crate::JointId) {
    let mut w = World::default();
    ground(&mut w);
    let q = DQuat::from_rotation_y(yaw);
    let r = 0.2;
    // The arm from a pivot 0.6 m up, 1 m behind, down to the hub: nothing but the rim reaches the ground.
    let (pivot, hub) = (DVec3::new(-1.0, 0.6, 0.15), DVec3::new(0.0, r, 0.15));
    let post = Pose::new(q * pivot, q);
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, post)).unwrap();
    let arm_shape = Shape::cuboid(DVec3::new((hub - pivot).length(), 0.04, 0.04));
    let lean = DQuat::from_rotation_arc(DVec3::X, (hub - pivot).normalize());
    let arm_at = Pose::new(q * ((pivot + hub) * 0.5), q * lean);
    let arm = w.add_body(&BodyDesc::dynamic(arm_shape, Material::ALUMINIUM, arm_at)).unwrap();
    let j = joint_here(&w, JointKind::Hinge { limits: None }, post, arm, q * pivot, q * DVec3::Z);
    w.add_joint(post, arm, &j).unwrap();
    let shape = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(r) };
    let turn = q * DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    // 0.05 mm into the ground: a cylinder placed exactly touching finds no contact in its first step (`rolling.rs`).
    let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(q * DVec3::new(0.0, r - 5e-5, 0.0), turn));
    d.angular_velocity = q * DVec3::Z * 20.0;
    let wheel = w.add_body(&d).unwrap();
    let j = joint_here(&w, JointKind::Hinge { limits: None }, arm, wheel, q * hub, q * DVec3::Z);
    let hinge = w.add_joint(arm, wheel, &j).unwrap();
    w.ignore_contacts(arm, wheel);
    (w, hinge)
}

/// The brake works the same turned about the vertical: Coulomb friction is isotropic, so the rig turned 0.5 rad
/// stops its wheel exactly as the unturned one does. Over a quarter second from first contact, the two hinges' rates
/// agree to 1e-9 rad/s and their angles to 1e-5 rad (measured: 1e-12 and 8e-7, the narrow phase's own difference at
/// first contact), and the brake takes the rate from 20 rad/s to under 1. Unturned, the contact's first
/// friction direction is one the hinges block: paired with a row of no mass, the old update froze both at their warm
/// start in every biased pass (none at first contact), and updated with the smaller mass it under-relaxed the turned
/// rig's free direction; the two rigs' angles stood 5.6e-3 rad apart (the round 12 review, finding 4).
#[test]
fn a_braked_wheel_stops_the_same_whichever_way_it_faces() {
    let run = |yaw: f64| {
        let (mut w, hinge) = braked_wheel(yaw);
        for _ in 0..64 {
            w.step();
        }
        assert_eq!(w.faults(), 0);
        match w.joint_motion(hinge) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => panic!("not a hinge"),
        }
    };
    let (a, b) = (run(0.0), run(0.5));
    assert!((a.0 - b.0).abs() < 1e-5 && (a.1 - b.1).abs() < 1e-9, "unturned {a:?}, turned {b:?}");
    assert!(a.1.abs() < 1.0, "the brake left the wheel at {} rad/s", a.1);
}
