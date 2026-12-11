//! Bodies at rest: they fall asleep, and stay where they lie when woken.

use kn_math::DVec3;

use super::ground;
use crate::{BodyDesc, Material, Pose, Shape, World};

/// Two of scene G's members (240 × 80 × 80 mm steel) lying on the ground, the upper across the lower or along it, are
/// in static equilibrium: they must come to rest and sleep within 2.5 s. They never slept, nor did scene G's pile of
/// fallen members (1,730 bodies awake for the last 18 s of a 24 s run): the solver leaves a resting stack about
/// `g h / 3` of downward speed and a slow rock, 0.05 rad/s, which the sleep test read as a speed in m/s; the corners
/// of an 80 mm member turning at that rate move 6 mm/s, under the sleep speed.
#[test]
fn two_small_members_lying_crossed_come_to_rest_and_sleep() {
    for angle in [0.0, 1.0] {
        let mut w = World::default();
        ground(&mut w);
        let size = DVec3::new(0.24, 0.08, 0.08);
        let lower = Pose::at(DVec3::new(0.0, 0.041, 0.0));
        let upper = Pose::new(DVec3::new(0.0, 0.123, 0.0), kn_math::DQuat::from_rotation_y(angle));
        for pose in [lower, upper] {
            w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, pose)).unwrap();
        }
        for _ in 0..150 {
            w.step();
        }
        assert_eq!(w.counts().1, 0, "crossed at {angle} rad: still awake after 2.5 s");
    }
}

/// A member asleep on the ground, woken by a block falling onto it, stays on the ground: its contact with the ground
/// is found in the step it wakes. It is not (a sleeping body is paired only with an awake one, and the wake comes
/// after the contacts are found): the member falls freely for that step, `g h` = 0.163 m/s, 1.4 mm into the ground,
/// and in scene G the jolt woke its neighbours to do the same, so the fallen pile never stayed asleep.
#[test]
#[ignore = "issue #69: finding a woken tree's contacts in its first step blew up fuzzed piles"]
fn a_sleeping_member_woken_by_a_falling_block_keeps_its_place() {
    let mut w = World::default();
    ground(&mut w);
    let size = DVec3::new(0.24, 0.08, 0.08);
    let member = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(DVec3::new(0.0, 0.041, 0.0))))
        .unwrap();
    for _ in 0..120 {
        w.step();
    }
    assert_eq!(w.counts().1, 0, "the member did not fall asleep");
    let rest = w.pose(member).unwrap().position.y;
    let block =
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(DVec3::new(0.0, 0.2, 0.0)));
    w.add_body(&block).unwrap();
    let mut woken = false;
    for _ in 0..20 {
        w.step();
        woken |= w.counts().1 == 2;
        let (y, vy) = (w.pose(member).unwrap().position.y, w.velocity(member).unwrap().0.y);
        assert!((y - rest).abs() < 1e-4 && vy.abs() < 0.02, "the member moved {} m at {vy} m/s", y - rest);
    }
    assert!(woken, "the block never woke the member");
}
