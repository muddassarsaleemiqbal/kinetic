//! A four-bar through its change points, where its loop's rows become dependent (the round 9 review, risk 6; #75).

use kn_math::{DQuat, DVec3};
use kn_units::NewtonMeters;

use super::joint_here;
use crate::{BodyDesc, BodyId, JointFriction, JointId, JointKind, Material, Pose, Settings, Shape, World};

/// A steel bar from `a` to `b`, 30 mm square, `z` m off the plane, moving with velocity `v` and turning at `om`
/// rad/s about z.
fn bar(w: &mut World, (a, b): (DVec3, DVec3), z: f64, v: DVec3, om: f64) -> BodyId {
    let d = b - a;
    let mut at = (a + b) * 0.5;
    at.z = z;
    let pose = Pose::new(at, DQuat::from_rotation_arc(DVec3::X, d.normalize()));
    let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::new(d.length(), 0.03, 0.03)), Material::STEEL, pose);
    desc.velocity = v;
    desc.angular_velocity = DVec3::Z * om;
    w.add_body(&desc).unwrap()
}

/// A parallelogram four-bar (cranks 0.5 m, its frame and coupler 1 m, its parts kept from touching) 0.6 rad up from its
/// frame and turning at `rate`, with dry friction in its crank's ground pin, which is a joint of the tree, and in its
/// rocker's, which closes the loop, N·m: its frame, crank, coupler and rocker, and those two pins.
fn parallelogram(gravity: DVec3, rate: f64, rubs: [f64; 2]) -> (World, [BodyId; 4], [JointId; 2]) {
    let mut w = World::new(Settings { gravity, ..Settings::default() });
    let frame = Pose::at(DVec3::new(0.5, -1.0, 0.0));
    let ground = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, frame)).unwrap();
    let start = 0.6_f64;
    let tip = DVec3::new(start.cos(), start.sin(), 0.0) * 0.5;
    let (far, turn) = (DVec3::X, DVec3::Z * rate);
    let crank = bar(&mut w, (DVec3::ZERO, tip), 0.0, turn.cross(tip * 0.5), rate);
    let coupler = bar(&mut w, (tip, far + tip), 0.1, turn.cross(tip), 0.0);
    let rocker = bar(&mut w, (far, far + tip), 0.0, turn.cross(tip * 0.5), rate);
    let hinge = JointKind::Hinge { limits: None };
    let mut pin = |a: BodyId, b: BodyId, at: DVec3, rub: f64| {
        let torque = NewtonMeters::new(rub);
        let d = joint_here(&w, hinge, a, b, at, DVec3::Z).with_friction(JointFriction { torque, ..Default::default() });
        w.add_joint(a, b, &d).unwrap()
    };
    let first = pin(ground, crank, DVec3::ZERO, rubs[0]);
    pin(crank, coupler, tip, 0.0);
    pin(coupler, rocker, far + tip, 0.0);
    let last = pin(ground, rocker, far, rubs[1]);
    let parts = [ground, crank, coupler, rocker];
    for (i, &a) in parts.iter().enumerate() {
        for &b in parts.iter().skip(i + 1) {
            w.ignore_contacts(a, b);
        }
    }
    (w, parts, [first, last])
}

/// The round 9 review's risk 6: the dense solve drops a row whose pivot falls below `DEPENDENT` of its diagonal, so a
/// loop near a real dependency could jump as a row is kept, then dropped. A parallelogram four-bar (cranks 0.5 m, its
/// frame and coupler 1 m, no gravity, its parts kept from touching) turning at 2 rad/s passes its two change points,
/// where all four bars lie on one line and the loop's rows in the plane lose a rank, twice in 2.5 s. It goes through
/// them as a parallelogram: both cranks' rates stay within 1e-3 of 2 rad/s at every step (measured: 6e-4 for one
/// step at each change point, 3e-5 elsewhere), and the two cranks stay parallel within 1 mrad.
#[test]
fn a_parallelogram_passes_its_change_points_without_a_jump() {
    let rate = -2.0;
    let (mut w, parts, _) = parallelogram(DVec3::ZERO, rate, [0.0; 2]);
    let [_, crank, _, rocker] = parts;
    let angle = |w: &World, b: BodyId| {
        let d = w.pose(b).unwrap().rotation * DVec3::X;
        d.y.atan2(d.x)
    };
    let (mut crossed, mut was) = (0, angle(&w, crank));
    for step in 0..600 {
        w.step();
        for b in [crank, rocker] {
            let om = w.velocity(b).unwrap().1.z;
            assert!((om - rate).abs() < 1e-3, "step {step}: a crank turns at {om} rad/s");
        }
        let apart = (angle(&w, crank) - angle(&w, rocker)).sin().abs();
        assert!(apart < 1e-3, "step {step}: the cranks are {apart} rad apart");
        let now = angle(&w, crank);
        if now.sin() * was.sin() <= 0.0 {
            crossed += 1;
        }
        was = now;
    }
    assert_eq!(crossed, 2, "the crank passed its change points {crossed} times");
}

/// Dry friction in the pin that closes the loop does what the same friction in the crank's own pin does: both turn as the
/// linkage turns, so by virtual work they are one torque. Its weight turns it down by `g cos θ (½ m l + m_c l)` = 42.9
/// N·m. At 45 N·m either pin holds it for ten seconds without a creep, the loop's reading that torque; at 30 it comes
/// down the same way by both, and against none it falls faster.
#[test]
fn friction_in_the_pin_that_closes_a_loop_holds_and_slips_as_a_tree_pins_does() {
    const G: f64 = 9.806_65;
    let turned = |rubs: [f64; 2], steps: usize| {
        let (mut w, parts, pins) = parallelogram(DVec3::NEG_Y * G, 0.0, rubs);
        assert!(!w.is_loop(pins[0]) && w.is_loop(pins[1]));
        for _ in 0..steps {
            w.step();
        }
        assert_eq!(w.faults(), 0);
        let d = w.pose(parts[1]).unwrap().rotation * DVec3::X;
        (0.6 - d.y.atan2(d.x), w.joint_load(pins[1]).unwrap().moment.length())
    };
    let bar = 0.5 * 0.03 * 0.03 * 7850.0;
    let weight = G * 0.6_f64.cos() * (bar * 0.5 + 2.0 * bar * 0.5);
    let (own, _) = turned([45.0, 0.0], 2400);
    let (loops, read) = turned([0.0, 45.0], 2400);
    assert!(own.abs() < 1e-9 && loops.abs() < 1e-6, "crept {own} and {loops} rad");
    assert!((read / weight - 1.0).abs() < 1e-3, "{read} N·m of {weight}");
    let ((own, _), (loops, _), (free, _)) = (turned([30.0, 0.0], 72), turned([0.0, 30.0], 72), turned([0.0; 2], 72));
    assert!((loops / own - 1.0).abs() < 0.01 && free > 2.0 * own, "{loops}, {own} and {free} rad");
}
