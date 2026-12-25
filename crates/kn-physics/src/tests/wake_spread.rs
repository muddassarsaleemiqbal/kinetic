//! A knock in one corner does not wake a yard away (`consistency.md`, "Sleep with drives at
//! rest"; `decisions.md` §1488). The machine solver holds a sleeper as rigidly as the ground, so
//! a strike has to wake what rests on the struck tree (§1402, `world/sleep.rs`). What it must not
//! do is wake everything that shares the ground with it: in a yard of machines and stacks, every
//! small knock would then wake the whole yard, the awake count would climb as the scene played,
//! and the frame would grow with it while the scene itself stayed the same size. That is what the
//! everything scene did on 2026-12-25, from 19 ms a frame fresh to 326 after four hours.
//!
//! What this holds is the floor: two stacks on one fixed slab are two islands, and a knock on one
//! must not reach the other. It does not hold the case that caused that scene's climb, where the
//! sleepers share an island with the struck tree; that one is a whole scene's behaviour over hours
//! and belongs to the soak's own checks, not to a test of a dozen bodies.

use kn_math::DVec3;

use super::joint_here;
use crate::{BodyDesc, JointKind, Material, Pose, Settings, Shape, World};

/// A yard: a hinged machine and a stack of boxes at the origin, another stack thirty metres off,
/// all on one fixed floor. Everything is left to fall asleep, then a box is dropped on the near
/// stack. The far stack is thirty metres from anything the box touches, so it must stay asleep.
#[test]
fn a_knock_in_one_corner_does_not_wake_a_yard_away() {
    let mut w = World::new(Settings::default());
    let floor = Shape::cuboid(DVec3::new(100.0, 0.4, 100.0));
    w.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(-DVec3::Y * 0.2)))
        .expect("the floor is the world's first body");

    // A machine, so the machine solver is in the world at all.
    let box_ = Shape::cuboid(DVec3::splat(0.4));
    let post = w
        .add_body(&BodyDesc::fixed(box_, Material::STEEL, Pose::at(DVec3::new(2.0, 0.2, 0.0))))
        .expect("a world of a dozen bodies takes a post");
    let arm = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::new(1.2, 0.1, 0.1)),
            Material::STEEL,
            Pose::at(DVec3::new(2.8, 0.45, 0.0)),
        ))
        .expect("a world of a dozen bodies takes an arm");
    let _hinge = w.add_joint(
        post,
        arm,
        &joint_here(&w, JointKind::Hinge { limits: None }, post, arm, DVec3::new(2.2, 0.45, 0.0), DVec3::Z),
    );
    assert!(_hinge.is_ok(), "the hinge is the world's only joint");

    let mut stack = |x: f64| {
        let lower = w
            .add_body(&BodyDesc::dynamic(box_, Material::WOOD, Pose::at(DVec3::new(x, 0.2, 0.0))))
            .expect("a world of a dozen bodies takes a box");
        let upper = w
            .add_body(&BodyDesc::dynamic(box_, Material::WOOD, Pose::at(DVec3::new(x, 0.6, 0.0))))
            .expect("a world of a dozen bodies takes a box");
        [lower, upper]
    };
    let near = stack(0.0);
    let far = stack(30.0);

    // Five seconds is long enough for a dropped-in stack to settle and fall asleep.
    for _ in 0..1200 {
        w.step();
    }
    for body in far {
        assert!(w.is_asleep(body), "the far stack has to be asleep before the knock, or the test says nothing");
    }

    // A box dropped on the near stack from 2 m: it lands within half a second and wakes what it
    // touches.
    w.add_body(&BodyDesc::dynamic(box_, Material::WOOD, Pose::at(DVec3::new(0.0, 2.6, 0.0))))
        .expect("a world of a dozen bodies takes one more box");
    for _ in 0..240 {
        w.step();
    }
    assert!(!w.is_asleep(near[1]), "the struck stack has to be awake, or the knock never landed");
    for body in far {
        assert!(
            w.is_asleep(body),
            "a knock thirty metres away woke the far stack: a wake is spreading through the floor"
        );
    }
}
