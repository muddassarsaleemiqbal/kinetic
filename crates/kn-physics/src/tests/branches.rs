//! A tree's light branches solved in blocks of their own (`kn-constraint`, `block/branch.rs`) against the exact
//! solve of the whole tree in one block.

use kn_math::{DQuat, DVec3};
use kn_units::{Meters, Newtons};

use super::joint_here;
use crate::{BodyDesc, BodyId, JointFriction, JointKind, Material, Pose, Settings, Shape, World};

/// A boom on a pinned cylinder at `x` along `base`: a steel barrel hinged to the base pushes a 2.5 m aluminium boom
/// through a rod on a slider (300 N of seal friction), the rod pinned to the boom 0.9 m out (a loop), a steel block
/// of `side` m welded to its tip. About 0.3 t: a light branch of the base.
fn boom(w: &mut World, base: BodyId, x: f64, side: f64) -> Vec<BodyId> {
    let (pivot, foot, rest) = (DVec3::new(x, 1.4, 0.0), DVec3::new(x + 0.6, 0.65, 0.0), -0.15_f64);
    let ahead = DVec3::new(rest.cos(), rest.sin(), 0.0);
    let pin = pivot + ahead * 0.9;
    let dir = (pin - foot).normalize();
    let turn = DQuat::from_rotation_arc(DVec3::X, dir);
    let cyl = |r: f64, l: f64| Shape::Cylinder { half_length: Meters::new(l / 2.0), radius: Meters::new(r) };
    let mut add =
        |shape: Shape, material: Material, pose: Pose| w.add_body(&BodyDesc::dynamic(shape, material, pose)).unwrap();
    let barrel = add(cyl(0.025, 0.5), Material::STEEL, Pose::new(foot + dir * 0.25, turn));
    let rod = add(cyl(0.011, 0.6), Material::STEEL, Pose::new(pin - dir * 0.3, turn));
    let boom_turn = DQuat::from_rotation_z(rest);
    let arm =
        add(Shape::cuboid(DVec3::new(2.5, 0.1, 0.08)), Material::ALUMINIUM, Pose::new(pivot + ahead * 1.25, boom_turn));
    let load_at = pivot + ahead * 2.35 - DVec3::Y * (0.05 + side / 2.0);
    let load = add(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::new(load_at, boom_turn));
    let hinge = JointKind::Hinge { limits: None };
    let d = joint_here(w, hinge, base, barrel, foot, DVec3::Z);
    w.add_joint(base, barrel, &d).unwrap();
    let mut d = joint_here(w, JointKind::Slider { limits: None }, barrel, rod, pin, dir);
    d.friction = JointFriction { force: Newtons::new(300.0), ..JointFriction::default() };
    w.add_joint(barrel, rod, &d).unwrap();
    let d = joint_here(w, hinge, base, arm, pivot, DVec3::Z);
    w.add_joint(base, arm, &d).unwrap();
    let d = joint_here(w, hinge, rod, arm, pin, DVec3::Z);
    w.add_joint(rod, arm, &d).unwrap();
    let d = joint_here(w, JointKind::Fixed, arm, load, pivot + ahead * 2.35 - DVec3::Y * 0.05, DVec3::Z);
    w.add_joint(arm, load, &d).unwrap();
    vec![barrel, rod, arm, load]
}

/// A 4 t steel beam on a hinge at its middle (a see-saw), a boom on a pinned cylinder at each end, one with a
/// 212 kg block and one with 27 kg: the booms swing down as their cylinders extend, and the beam tips. Stepped for
/// 1 s with or without the split; every body's position.
fn see_saw(branches: bool) -> Vec<DVec3> {
    let mut w = World::new(Settings { branch_blocks: branches, ..Settings::default() });
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * 0.4)))
        .unwrap();
    let beam_shape = Shape::cuboid(DVec3::new(4.0, 0.25, 0.5));
    let beam = w.add_body(&BodyDesc::dynamic(beam_shape, Material::STEEL, Pose::at(DVec3::Y * 0.65))).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, beam, DVec3::Y * 0.65, DVec3::Z);
    w.add_joint(post, beam, &d).unwrap();
    let mut bodies = vec![beam];
    bodies.extend(boom(&mut w, beam, -1.9, 0.3));
    bodies.extend(boom(&mut w, beam, 0.3, 0.15));
    for _ in 0..60 {
        w.step();
    }
    bodies.iter().map(|&b| w.pose(b).unwrap().position).collect()
}

/// Each boom weighs under a fifteenth of the rest, so it has blocks of its own, and its loop and seal friction are
/// solved apart from the other's, which it reaches only through the beam. After 1 s, in which a body moves 0.5 m and
/// the beam tips, every body stands within 10 µm of where the exact solve puts it (measured: 0.9 µm).
#[test]
fn light_branches_solved_apart_move_as_the_whole_tree_solved_at_once() {
    let (split, exact) = (see_saw(true), see_saw(false));
    let moved = exact.iter().zip(see_saw_start()).map(|(a, b)| (*a - b).length()).fold(0.0, f64::max);
    assert!(moved > 0.3, "the booms barely moved ({moved} m): nothing to compare");
    for (i, (a, b)) in split.iter().zip(&exact).enumerate() {
        assert!((*a - *b).length() < 1e-5, "body {i}: {} m apart", (*a - *b).length());
    }
}

/// The bodies' positions before any step.
fn see_saw_start() -> Vec<DVec3> {
    let mut w = World::default();
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * 0.4)))
        .unwrap();
    let beam = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::new(4.0, 0.25, 0.5)),
            Material::STEEL,
            Pose::at(DVec3::Y * 0.65),
        ))
        .unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, beam, DVec3::Y * 0.65, DVec3::Z);
    w.add_joint(post, beam, &d).unwrap();
    let mut bodies = vec![beam];
    bodies.extend(boom(&mut w, beam, -1.9, 0.3));
    bodies.extend(boom(&mut w, beam, 0.3, 0.15));
    bodies.iter().map(|&b| w.pose(b).unwrap().position).collect()
}
