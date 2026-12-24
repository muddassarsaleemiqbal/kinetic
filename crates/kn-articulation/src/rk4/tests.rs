//! A shaft alone in the world's bearings steps by its one acceleration as four stages step it.

use kn_body::{Pose, Si, Sv};
use kn_math::{DQuat, DVec3};
use kn_units::NewtonMeterSecondsPerRadian;

use crate::joint::Compliance;
use crate::{Held, JointDesc, JointKind, JointPos, Link, LinkDynamics, Parent, Stage, Tree};

const H: f64 = 1.0 / 240.0;
const G: DVec3 = DVec3::new(0.0, -9.81, 0.0);

/// A flywheel in a frame aslant, turning, driven and damped, with a gear's moment held on it.
fn shaft() -> Tree {
    let axis = DVec3::X;
    let mut desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::new(1.0, 2.0, 3.0), DVec3::ZERO, axis);
    desc.compliance = Compliance { angular_damping: NewtonMeterSecondsPerRadian::new(0.7), ..Compliance::default() };
    let link = Link {
        body: 0,
        parent: Parent::World(0),
        joint: Some((0, desc)),
        q: JointPos::Angle(0.4),
        qd: DVec3::new(120.0, 0.0, 0.0),
        pose: Pose::IDENTITY,
        mass: 30.0,
        inertia: DVec3::new(0.9, 0.5, 0.5),
        added: Si::ZERO,
        damping: Si::ZERO,
        force: DVec3::new(5.0, 7.0, 0.0),
        torque: DVec3::new(20.0, -4.0, 9.0),
        v: Sv::ZERO,
        dyn_: LinkDynamics { drive: 35.0, drive_damping: 1.3, ..LinkDynamics::default() },
        rk: Stage::default(),
        riders: Vec::new(),
        slide: None,
    };
    let held = Held {
        link: 0,
        local: DVec3::new(0.0, 0.2, 0.0),
        force: DVec3::ZERO,
        moment: DVec3::ZERO,
        tau: DVec3::new(-60.0, 0.0, 0.0),
        joint: None,
        stop: false,
        row: None,
    };
    let mut t = Tree { links: vec![link], held: vec![held], ..Tree::default() };
    t.forward_kinematics(&[Pose::IDENTITY]);
    t
}

#[test]
fn a_shaft_steps_by_its_one_acceleration_as_by_four_stages() {
    let statics = [Pose::new(DVec3::new(0.1, 0.2, 0.3), DQuat::from_rotation_y(0.7))];
    let mut even = shaft();
    even.forward_kinematics(&statics);
    let mut staged = even.clone();
    assert!(even.turns_evenly());
    for _ in 0..240 {
        assert!(even.even_step(&statics, G, H, H) && staged.rk4_step(&statics, G, H, H));
        let (a, b) = (&even.links[0], &staged.links[0]);
        let angle = |q| if let JointPos::Angle(q) = q { q } else { f64::NAN };
        assert!((a.qd.x - b.qd.x).abs() < 1e-10 && (angle(a.q) - angle(b.q)).abs() < 1e-10, "{a:?} against {b:?}");
        assert!(a.pose.rotation.dot(b.pose.rotation).abs() > 1.0 - 1e-12);
    }
    // It has slowed, so the rates were not equal for want of any change.
    assert!(even.links[0].qd.x < 100.0, "{:?}", even.links[0].qd);
}

/// A force held beside the axis has another lever at each angle, so that shaft is stepped by stages.
#[test]
fn a_shaft_pushed_beside_its_axis_does_not_turn_evenly() {
    let mut t = shaft();
    t.held[0].force = DVec3::X;
    assert!(!t.turns_evenly());
}
