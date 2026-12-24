//! A ball joint's limits ([`crate::BallLimits`]).

use kn_math::{DQuat, DVec3};
use kn_units::Radians;

use crate::{BallLimits, BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, Settings, Shape, World};

/// A 1 m steel bar standing on a ball joint on a fixed block, its axis up the bar.
fn mast() -> (World, BodyId, JointId) {
    let mut w = World::new(Settings::default());
    let block = Shape::cuboid(DVec3::splat(0.2));
    let base = w.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::at(DVec3::Y * -0.1))).unwrap();
    let bar = Shape::cuboid(DVec3::new(0.06, 1.0, 0.04));
    let mast = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, Pose::at(DVec3::Y * 0.5))).unwrap();
    let ball = JointDesc::new(JointKind::Ball, DVec3::Y * 0.1, DVec3::Y * -0.5, DVec3::Y);
    let joint = w.add_joint(base, mast, &ball).unwrap();
    (w, mast, joint)
}

fn limits(swing: f64, twist: [f64; 2]) -> BallLimits {
    BallLimits { swing: Radians::new(swing), twist: twist.map(Radians::new) }
}

/// Pushed over eight ways round, the mast falls to its cone and lies against it, held there by its stop alone;
/// let go of its limits it falls on.
#[test]
fn a_mast_falls_to_its_cone_and_rests_on_it() {
    for k in 0..8 {
        let (mut w, mast, joint) = mast();
        assert!(w.set_ball_limits(joint, Some(limits(0.5, [-0.3, 0.3]))));
        let round = f64::from(k) * core::f64::consts::FRAC_PI_4 + 0.1;
        let push = DVec3::new(kn_math::det::cos(round), 0.0, kn_math::det::sin(round)) * 200.0;
        let mut most = 0.0;
        for step in 0..960 {
            if step < 24 {
                let top = w.pose(mast).unwrap().transform_point(DVec3::Y * 0.5);
                w.apply_force(mast, push, top);
            }
            w.step();
            most = kn_math::det::max(most, w.ball_turn(joint).unwrap()[0].value());
        }
        let [swing, _] = w.ball_turn(joint).unwrap().map(Radians::value);
        assert!((swing - 0.5).abs() < 2e-3 && most < 0.505, "{k}: at {swing}, {most} at most");
        let lean = w.pose(mast).unwrap().rotation * DVec3::Y;
        assert!(DVec3::new(lean.x, 0.0, lean.z).normalize().dot(push / 200.0) > 0.999, "{k}: {lean}");
        // Pushed any way round it is left turning round the cone, which nothing slows: even square, its top moves
        // 5.2 mm in half a second at 5.7 mm/s, past the sleep window's 2 mm, so it stays awake. It slept here while a
        // tree under the sleep speed counted as still whatever its points did, which froze that creep (§1417).
        assert!(w.velocity(mast).unwrap().0.length() < 0.01, "{k}");
        assert!(w.counts().1 > 0, "{k}: asleep on its cone, though it is still coming round it");
        // Locked there and stepped, it is where it was, and its stop takes it again when it is let go.
        w.lock_joint(joint, crate::Effort::Torque(kn_units::NewtonMeters::new(1e5))).unwrap();
        for step in 0..120 {
            if step == 60 {
                assert!(w.unlock_joint(joint));
            }
            w.step();
        }
        assert!((w.ball_turn(joint).unwrap()[0].value() - swing).abs() < 1e-3, "{k}: moved");
        assert!(w.set_ball_limits(joint, Some(BallLimits::cone(Radians::new(0.5)))));
        assert!(w.set_ball_limits(joint, None) && w.ball_limits(joint).is_none());
        for _ in 0..120 {
            w.step();
        }
        assert!(w.ball_turn(joint).unwrap()[0].value() > 0.6, "{k}");
    }
}

/// Twisted one way and then the other in no gravity, swung over to one side or straight, it stops at each end of its
/// range and swings on freely; a save made against a stop goes on bit for bit.
#[test]
fn it_twists_within_its_range_wherever_it_has_swung() {
    for tilt in [0.0, 0.7] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let block = Shape::cuboid(DVec3::splat(0.2));
        let base = w.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::IDENTITY)).unwrap();
        let lean = DQuat::from_rotation_z(tilt);
        let disc = Shape::cuboid(DVec3::new(0.5, 0.05, 0.4));
        let at = Pose::new(DVec3::Y * 0.1 + lean * (DVec3::Y * 0.3), lean);
        let head = w.add_body(&BodyDesc::dynamic(disc, Material::STEEL, at)).unwrap();
        let ball = JointDesc::new(JointKind::Ball, DVec3::Y * 0.1, DVec3::Y * -0.3, DVec3::Y);
        let joint = w.add_joint(base, head, &ball).unwrap();
        assert!(w.set_ball_limits(joint, Some(limits(1.2, [-0.4, 0.9]))));
        for (moment, end) in [(40.0, 0.9), (-40.0, -0.4), (40.0, 0.9)] {
            let mut past: f64 = 0.0;
            for _ in 0..480 {
                let at = w.pose(head).unwrap();
                let (arm, push) = (at.rotation * DVec3::Z * 0.2, at.rotation * DVec3::X * (moment / 0.4));
                w.apply_force(head, push, at.position + arm);
                w.apply_force(head, -push, at.position - arm);
                w.step();
                let twist = w.ball_turn(joint).unwrap()[1].value();
                past = past.max(twist - 0.9).max(-0.4 - twist);
            }
            let twist = w.ball_turn(joint).unwrap()[1].value();
            assert!((twist - end).abs() < 3e-3 && past < 0.02, "{tilt}: {twist} for {end}, {past} past");
        }
        let mut kept = World::restore(&w.save().unwrap()).unwrap();
        for _ in 0..60 {
            w.step();
            kept.step();
        }
        let bits = |w: &World| w.pose(head).unwrap().rotation.to_array().map(f64::to_bits);
        assert_eq!(bits(&w), bits(&kept));
    }
}

/// Limits that are no range, and joints that are no ball, are refused and counted; a broken joint's stops go with it.
#[test]
fn what_cannot_be_limited_is_refused() {
    let (mut w, mast, joint) = mast();
    let refused = w.refused();
    for bad in [limits(0.0, [-1.0, 1.0]), limits(4.0, [-1.0, 1.0]), limits(1.0, [0.2, 1.0]), limits(1.0, [-1.0, 9.0])] {
        assert!(!w.set_ball_limits(joint, Some(bad)));
    }
    let wall = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::at(DVec3::Y * 1.5)));
    let weld = JointDesc::new(JointKind::Fixed, DVec3::Y * -0.5, DVec3::Y * 0.5, DVec3::X);
    let weld = w.add_joint(wall.unwrap(), mast, &weld).unwrap();
    assert!(!w.set_ball_limits(weld, Some(limits(1.0, [-1.0, 1.0]))));
    assert_eq!(w.refused(), refused + 5);
    assert!(w.set_ball_limits(joint, Some(limits(1.0, [-1.0, 1.0]))));
    assert!(w.break_joint_now(joint));
    assert!(w.ball_limits(joint).is_none() && w.externals.iter().all(|e| e.sides.iter().all(Option::is_none)));
}
