//! Any joint of a loop may be the last one joined (`world/closing.rs`): the same linkage built in every order moves the
//! same, its cylinder's slide, its stops and its drive where they were put.

use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter, Newtons, Radians};

use super::joint_here;
use crate::{
    BodyDesc, BodyId, Drive, JointId, JointKind, JointMotion, Material, Pose, RowSide, Settings, Shape, World,
};

const G: f64 = 9.806_65;

/// A steel bar from `a` to `b`, `side` square.
fn bar(w: &mut World, a: DVec3, b: DVec3, side: f64) -> BodyId {
    let d = b - a;
    let pose = Pose::new((a + b) * 0.5, DQuat::from_rotation_arc(DVec3::X, d.normalize()));
    let shape = Shape::cuboid(DVec3::new(d.length(), side, side));
    w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).unwrap()
}

/// A boom 2 m long pinned at the origin, level, with a cylinder from a foot 0.8 m below and 0.3 m out to 1.1 m along it.
/// Its four joints (the boom's pivot, the barrel's foot, the slide, the rod's eye) are joined in `order`; its parts do
/// not touch.
fn boom(order: [usize; 4]) -> (World, BodyId, [JointId; 4]) {
    let mut w = World::new(Settings { gravity: DVec3::NEG_Y * G, ..Settings::default() });
    let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::NEG_Y * 2.0));
    let post = w.add_body(&post).unwrap();
    let (foot, eye) = (DVec3::new(0.3, -0.8, 0.0), DVec3::new(1.1, 0.0, 0.0));
    let along = (eye - foot).normalize();
    let boom = bar(&mut w, DVec3::ZERO, DVec3::X * 2.0, 0.06);
    let barrel = bar(&mut w, foot, foot + along * 0.7, 0.08);
    let rod = bar(&mut w, eye - along * 0.7, eye, 0.04);
    let parts = [post, boom, barrel, rod];
    for (i, &a) in parts.iter().enumerate() {
        for &b in parts.iter().skip(i + 1) {
            w.ignore_contacts(a, b);
        }
    }
    let hinge = JointKind::Hinge { limits: None };
    let slide = JointKind::Slider { limits: Some([Meters::new(-0.05), Meters::new(0.3)]) };
    let all = [
        (post, boom, hinge, DVec3::ZERO, DVec3::Z),
        (post, barrel, hinge, foot, DVec3::Z),
        (barrel, rod, slide, eye - along * 0.5, along),
        (rod, boom, hinge, eye, DVec3::Z),
    ];
    let mut ids = [None; 4];
    for k in order {
        let (a, b, kind, at, axis) = all[k];
        let d = joint_here(&w, kind, a, b, at, axis);
        ids[k] = Some(w.add_joint(a, b, &d).unwrap());
    }
    (w, boom, ids.map(Option::unwrap))
}

/// How far the boom is up, rad.
fn up(w: &World, boom: BodyId) -> f64 {
    let d = w.pose(boom).unwrap().rotation * DVec3::X;
    d.y.atan2(d.x)
}

/// A boom's cylinder pushes 4 kN against 2 kN·s/m, joined in each of the twenty-four orders its four joints have: the slide
/// is in the tree in each, the boom rises along the same path to a part in 10⁴, and stands at the slide's stop at last.
#[test]
fn a_cylinder_lifts_its_boom_whichever_joint_was_last() {
    let mut first: Option<[f64; 2]> = None;
    for n in 0..24 {
        let mut left = vec![0, 1, 2, 3];
        let order = [left.remove(n / 6), left.remove(n % 6 / 2), left.remove(n % 2), left.remove(0)];
        let (mut w, boom, pins) = boom(order);
        assert!(!w.is_loop(pins[2]) && pins.iter().filter(|&&j| w.is_loop(j)).count() == 1, "{order:?}");
        let damping = NewtonSecondsPerMeter::new(2000.0);
        w.set_joint_drive(pins[2], Drive::Force { force: Newtons::new(4000.0), damping });
        let mut seen = [0.0; 2];
        for (k, steps) in [48, 960].into_iter().enumerate() {
            for _ in 0..steps {
                w.step();
            }
            seen[k] = up(&w, boom);
        }
        assert_eq!((w.faults(), w.refused()), (0, 0), "{order:?}");
        let Some(JointMotion::Sliding { travel, .. }) = w.joint_motion(pins[2]) else { panic!("no slide") };
        assert!((travel.value() - 0.3).abs() < 1e-6, "{order:?}: {} m", travel.value());
        let [a, b] = *first.get_or_insert(seen);
        assert!(seen[0] > 0.02 && (seen[0] / a - 1.0).abs() < 1e-4 && (seen[1] / b - 1.0).abs() < 1e-6, "{order:?}");
    }
}

/// A pin that closes a loop is put in the tree when it is first driven, and when a row of its own is put on it; the
/// linkage does not feel it. One with stops, joined last, stops the boom there.
#[test]
fn a_pin_last_joined_takes_a_drive_a_row_and_stops() {
    let (mut w, boom, pins) = boom([1, 2, 3, 0]);
    assert!(w.is_loop(pins[0]));
    for _ in 0..24 {
        w.step();
    }
    let (was, turning) = (up(&w, boom), w.velocity(boom).unwrap().1.z);
    let damping = NewtonMeterSecondsPerRadian::new(50.0);
    w.set_joint_drive(pins[0], Drive::Torque { torque: NewtonMeters::new(800.0), damping });
    assert!(!w.is_loop(pins[0]) && w.refused() == 0);
    assert!((up(&w, boom) - was).abs() < 1e-9 && (w.velocity(boom).unwrap().1.z - turning).abs() < 1e-6);
    let (mut w, _, pins) = boom_with_row();
    assert!(!w.is_loop(pins[0]));
    w.step();
    assert_eq!(w.faults(), 0);
    let kind = JointKind::Hinge { limits: Some([Radians::new(-0.02), Radians::new(1.0)]) };
    let (mut w, boom, stop) = stopped(kind);
    for _ in 0..480 {
        w.step();
    }
    assert!(!w.is_loop(stop) && (up(&w, boom) + 0.02).abs() < 1e-6, "{} rad", up(&w, boom));
}

/// The boom with a row on its pivot, which was joined last.
fn boom_with_row() -> (World, BodyId, [JointId; 4]) {
    let (mut w, boom, pins) = boom([1, 2, 3, 0]);
    let kind = crate::ExternalKind::Bounded { cap: 100.0, slope: 0.0, rate: 0.0 };
    w.add_external_row(&[RowSide::Joint { joint: pins[0], j: DVec3::X }], kind).unwrap();
    (w, boom, pins)
}

/// A boom held level by a link from its tip to a post, the pivot joined last with stops of `kind`.
fn stopped(kind: JointKind) -> (World, BodyId, JointId) {
    let mut w = World::new(Settings { gravity: DVec3::NEG_Y * G, ..Settings::default() });
    let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::NEG_Y * 2.0));
    let post = w.add_body(&post).unwrap();
    let (tip, far) = (DVec3::X * 2.0, DVec3::new(3.0, 0.4, 0.0));
    let boom = bar(&mut w, DVec3::ZERO, tip, 0.06);
    let link = bar(&mut w, tip, far, 0.04);
    let carriage =
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(far))).unwrap();
    let parts = [post, boom, link, carriage];
    for (i, &a) in parts.iter().enumerate() {
        for &b in parts.iter().skip(i + 1) {
            w.ignore_contacts(a, b);
        }
    }
    let hinge = JointKind::Hinge { limits: None };
    let mut join = |a: BodyId, b: BodyId, kind: JointKind, at: DVec3, axis: DVec3| {
        let d = joint_here(&w, kind, a, b, at, axis);
        w.add_joint(a, b, &d).unwrap()
    };
    join(post, carriage, JointKind::Slider { limits: None }, far, DVec3::X);
    join(carriage, link, hinge, far, DVec3::Z);
    join(link, boom, hinge, tip, DVec3::Z);
    let stop = join(post, boom, kind, DVec3::ZERO, DVec3::Z);
    (w, boom, stop)
}
