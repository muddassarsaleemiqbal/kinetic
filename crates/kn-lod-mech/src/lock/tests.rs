//! A door and a braked arm on a post, looked at 60 times a second from far away.

use kn_lod_core::SimLod;
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Drive, Effort, JointDesc, JointFriction, JointId, JointKind, Material, Pose, Shape, World,
};
use kn_units::{NewtonMeters, Newtons, Seconds};

use super::Locker;

/// Hangs a part of `size` at `at` from the static `post` on a hinge at `hinge` about `axis`, held by `friction` N·m.
fn hang(
    w: &mut World,
    post: BodyId,
    (size, at): (DVec3, DVec3),
    (hinge, axis): (DVec3, DVec3),
    friction: f64,
) -> (BodyId, JointId) {
    let part = Pose::new(at, DQuat::IDENTITY);
    let body = w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, part)).unwrap();
    let post_at = w.pose(post).unwrap().position;
    let torque = NewtonMeters::new(friction);
    let desc = JointDesc::new(JointKind::Hinge { limits: None }, hinge - post_at, hinge - at, axis)
        .with_friction(JointFriction { torque, force: Newtons::ZERO });
    (body, w.add_joint(post, body, &desc).unwrap())
}

/// A door swung at about 1 rad/s stops on its friction and locks half a second later, not before; a blow that asks
/// more than its friction frees it in the step after, and once it has stopped it locks again, after four times as long if
/// its last lock was let go at once. An arm whose weight
/// takes 90 % of its friction stays free until a brake is said to hold it, and is freed when the brake is said to be
/// off, and again when it is driven. At full detail every joint is free.
#[test]
fn a_joint_locks_while_it_stands_still_and_only_far_away() {
    let mut w = World::default();
    let post = Pose::new(DVec3::Y * 3.0, DQuat::IDENTITY);
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, post)).unwrap();
    let door = (DVec3::new(1.0, 1.0, 0.03), DVec3::new(0.7, 3.0, 0.0));
    let (door, swings) = hang(&mut w, post, door, (DVec3::new(0.2, 3.0, 0.0), DVec3::Y), 100.0);
    let weight = Material::STEEL.density.value() * 0.01 * 9.806_65 * 0.5;
    let arm = (DVec3::new(1.0, 0.1, 0.1), DVec3::new(-0.7, 3.0, 0.0));
    let (_, bears) = hang(&mut w, post, arm, (DVec3::new(-0.2, 3.0, 0.0), DVec3::Z), weight / 0.9);
    let mut locker = Locker::new(&[swings, bears]);
    let far = |w: &mut World, locker: &mut Locker| {
        for _ in 0..4 {
            w.step();
        }
        locker.look(w, SimLod::Reduced, Seconds::new(1.0 / 60.0));
    };
    // The first swings it open, the second finds it locked for a while, the third just locked.
    for (blow, wait) in [(0, 30), (1, 30), (2, 120)] {
        if blow == 1 {
            for _ in 0..20 {
                far(&mut w, &mut locker);
            }
        }
        // A blow of 4 kN at its free edge for 25 ms: about 1.2 rad/s.
        for k in 0..6 {
            let pose = w.pose(door).unwrap();
            w.apply_force(door, pose.rotation * DVec3::Z * 4e3, pose.transform_point(DVec3::X * 0.5));
            w.step();
            // Locked, it takes the first step as part of the post.
            assert_eq!(w.is_locked(swings), blow > 0 && k == 0);
        }
        let (mut moving, mut still) = (0, 0);
        while !w.is_locked(swings) && moving + still < 600 {
            let turning = w.velocity(door).unwrap().1.length();
            if turning < 1e-4 {
                still += 1
            } else {
                moving += 1
            }
            far(&mut w, &mut locker);
        }
        assert!(moving > 20 && (wait - 1..=wait + 1).contains(&still), "{moving} frames swinging, {still} standing");
    }
    assert_eq!(locker.locked(&w), (1, 2));
    let brake = |t: f64| Effort::Torque(NewtonMeters::new(t));
    locker.hold(&mut w, bears, brake(weight));
    far(&mut w, &mut locker);
    assert_eq!(locker.locked(&w), (2, 2));
    assert_eq!(w.moving_parts(), (0, 0), "both stand as part of the post");
    locker.hold(&mut w, bears, brake(0.0));
    assert!(!w.is_locked(bears));
    locker.hold(&mut w, bears, brake(weight));
    for _ in 0..40 {
        far(&mut w, &mut locker);
    }
    assert!(w.is_locked(bears));
    w.set_joint_drive(bears, Drive::Torque { torque: NewtonMeters::new(5.0), damping: Default::default() });
    assert!(!w.is_locked(bears) && w.is_locked(swings));
    locker.look(&mut w, SimLod::Full, Seconds::new(1.0 / 60.0));
    assert_eq!(locker.locked(&w), (0, 2));
}
