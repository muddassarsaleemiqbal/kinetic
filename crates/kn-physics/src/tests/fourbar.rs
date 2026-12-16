//! A four-bar through its change points, where its loop's rows become dependent (the round 9 review, risk 6; #75).

use kn_math::{DQuat, DVec3};

use super::joint_here;
use crate::{BodyDesc, BodyId, JointKind, Material, Pose, Settings, Shape, World};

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

/// The round 9 review's risk 6: the dense solve drops a row whose pivot falls below `DEPENDENT` of its diagonal, so a
/// loop near a real dependency could jump as a row is kept, then dropped. A parallelogram four-bar (cranks 0.5 m, its
/// frame and coupler 1 m, no gravity, its parts kept from touching) turning at 2 rad/s passes its two change points,
/// where all four bars lie on one line and the loop's rows in the plane lose a rank, twice in 2.5 s. It goes through
/// them as a parallelogram: both cranks' rates stay within 1e-3 of 2 rad/s at every step (measured: 6e-4 for one
/// step at each change point, 3e-5 elsewhere), and the two cranks stay parallel within 1 mrad.
#[test]
fn a_parallelogram_passes_its_change_points_without_a_jump() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let frame = Pose::at(DVec3::new(0.5, -1.0, 0.0));
    let ground = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, frame)).unwrap();
    let (rate, start) = (-2.0_f64, 0.6_f64);
    let tip = DVec3::new(start.cos(), start.sin(), 0.0) * 0.5;
    let (far, turn) = (DVec3::X, DVec3::Z * rate);
    let crank = bar(&mut w, (DVec3::ZERO, tip), 0.0, turn.cross(tip * 0.5), rate);
    let coupler = bar(&mut w, (tip, far + tip), 0.1, turn.cross(tip), 0.0);
    let rocker = bar(&mut w, (far, far + tip), 0.0, turn.cross(tip * 0.5), rate);
    let hinge = JointKind::Hinge { limits: None };
    for (a, b, at) in
        [(ground, crank, DVec3::ZERO), (crank, coupler, tip), (coupler, rocker, far + tip), (ground, rocker, far)]
    {
        let d = joint_here(&w, hinge, a, b, at, DVec3::Z);
        w.add_joint(a, b, &d).unwrap();
    }
    let parts = [ground, crank, coupler, rocker];
    for (i, &a) in parts.iter().enumerate() {
        for &b in parts.iter().skip(i + 1) {
            w.ignore_contacts(a, b);
        }
    }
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
