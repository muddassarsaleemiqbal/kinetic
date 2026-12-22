//! Rows on a body whose linkage closes a loop: a tyre's springs on an upright between two arms.

use kn_math::{DQuat, DVec3};

use super::joint_here;
use crate::{BodyDesc, BodyId, ExternalKind, JointKind, Material, Pose, RowSide, Settings, Shape, World};

/// An upright hangs from a fixed post on two light arms, 0.4 m long and level, 0.3 m apart: a parallelogram, one of its
/// four hinges closing the loop. A strut's steady 6 kN pushes the lower arm down in the middle, and two stuck
/// treads' springs hold the upright's foot, one up and one sideways, as a tyre's carcass does. The arms swinging carry the foot inwards, by `L (1 − cos θ)` where it drops `L sin θ`, so each spring
/// bends by just what the foot moved along it, to 10 nm, after the force has pressed for a second and again after it
/// has gone.
///
/// The tree's free motion, its loop open, throws the pushed arm millimetres a substep, and the projection takes it back.
/// Rows that never read that part of their body's move ended the first second 21 mm and 17 mm from it (decision §553).
#[test]
fn rows_on_a_looped_linkage_bend_with_what_their_body_moves() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut add = |desc: BodyDesc| -> BodyId { w.add_body(&desc).unwrap() };
    let post = Shape::cuboid(DVec3::new(0.1, 0.5, 0.1));
    let post = add(BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::new(-0.05, 0.0, 0.0))));
    let level = |y: f64| Pose::new(DVec3::new(0.2, y, 0.0), DQuat::IDENTITY);
    let arm = Shape::cuboid(DVec3::new(0.4, 0.02, 0.05));
    let [lower, upper] = [-0.15, 0.15].map(|y| add(BodyDesc::dynamic(arm, Material::STEEL, level(y))));
    let upright = Shape::cuboid(DVec3::new(0.1, 0.4, 0.1));
    let upright = add(BodyDesc::dynamic(upright, Material::STEEL, Pose::at(DVec3::new(0.4, 0.0, 0.0))));
    let hinge = JointKind::Hinge { limits: None };
    for (a, b, x, y) in
        [(post, lower, 0.0, -0.15), (lower, upright, 0.4, -0.15), (post, upper, 0.0, 0.15), (upper, upright, 0.4, 0.15)]
    {
        let d = joint_here(&w, hinge, a, b, DVec3::new(x, y, 0.0), DVec3::Z);
        w.add_joint(a, b, &d).unwrap();
    }
    for b in [post, lower, upper, upright] {
        w.set_group(b, 1);
    }
    let foot = DVec3::new(0.1, -0.35, 0.0);
    let start = w.pose(upright).unwrap().transform_point(foot);
    let rows = [(DVec3::X, 150e3), (DVec3::Y, 60e3)].map(|(axis, stiffness)| {
        let side = RowSide::Body { body: upright, force: axis, point: start, moment: DVec3::ZERO };
        let kind = ExternalKind::Series { stiffness, damping: 3e3, deflection: 0.0, tread: 0.0, drift: 0.0, cap: 1e9 };
        (axis, w.add_external_row(&[side], kind).unwrap())
    });
    for (push, drop) in [(6_000.0, true), (0.0, false)] {
        for _ in 0..240 {
            let middle = w.pose(lower).unwrap().position;
            w.apply_force(lower, DVec3::NEG_Y * push, middle);
            w.wake(upright);
            w.step();
        }
        let moved = w.pose(upright).unwrap().transform_point(foot) - start;
        assert_eq!(moved.y < -0.04 && moved.x < -0.002, drop, "the foot moved {moved}");
        for (axis, row) in rows {
            let bend = w.external_row_position(row).unwrap();
            assert!((bend - moved.dot(axis)).abs() < 1e-8, "bent {bend} for {} m along {axis}", moved.dot(axis));
        }
    }
}
