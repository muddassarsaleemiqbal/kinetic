//! A tree's light branches solved in blocks of their own (`kn-constraint`, `block/branch.rs`) against the exact
//! solve of the whole tree in one block.

use super::sixtieth;
use kn_math::{DQuat, DVec3};
use kn_units::{Meters, Newtons};

use super::joint_here;
use crate::{BodyDesc, BodyId, JointFriction, JointKind, Material, Pose, Settings, Shape, World};

/// A boom on a pinned cylinder at `x` along `base`: a steel barrel hinged to the base pushes a 2.5 m aluminium boom
/// through a rod on a slider (`seal` N of seal friction), the rod pinned to the boom 0.9 m out (a loop), a steel
/// block of `side` m welded to its tip. About 0.3 t: a light branch of the base.
fn boom(w: &mut World, base: BodyId, x: f64, side: f64, seal: f64) -> Vec<BodyId> {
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
    d.friction = JointFriction { force: Newtons::new(seal), ..JointFriction::default() };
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
/// 212 kg block and one with 27 kg, their seals' friction `seal` N: the booms swing down as their cylinders extend,
/// and the beam tips. The world and its moving bodies.
fn see_saw_world(branches: bool, seal: f64) -> (World, Vec<BodyId>) {
    let mut w = World::new(Settings { branch_blocks: branches, ..Settings::default() });
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * 0.4)))
        .unwrap();
    let beam_shape = Shape::cuboid(DVec3::new(4.0, 0.25, 0.5));
    let beam = w.add_body(&BodyDesc::dynamic(beam_shape, Material::STEEL, Pose::at(DVec3::Y * 0.65))).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, beam, DVec3::Y * 0.65, DVec3::Z);
    w.add_joint(post, beam, &d).unwrap();
    let mut bodies = vec![beam];
    bodies.extend(boom(&mut w, beam, -1.9, 0.3, seal));
    bodies.extend(boom(&mut w, beam, 0.3, 0.15, seal));
    (w, bodies)
}

/// [`see_saw_world`] with 300 N seals, stepped for a third of a second with or without the split; every body's
/// position.
fn see_saw(branches: bool) -> Vec<DVec3> {
    let (mut w, bodies) = see_saw_world(branches, 300.0);
    for _ in 0..20 {
        sixtieth(&mut w);
    }
    bodies.iter().map(|&b| w.pose(b).unwrap().position).collect()
}

/// Each boom weighs under a fifteenth of the rest, so it has blocks of its own, and its loop and seal friction are
/// solved apart from the other's, which it reaches only through the beam. After a third of a second, in which the
/// booms move 2.7 cm, every body stood within 160 µm of where the exact solve puts it (measured: 61 µm) before the last change below. The booms'
/// arms rest on the beam their loops and seals stand on, and while those contacts and the blocks were solved once each a
/// pass the booms moved 5.2 cm and the bodies stood 23 µm apart; solved until they agree (`kn-constraint`,
/// `Part::sweep`, issue #132), 2.7 cm. How far the swing carries them in a third of a second is not a figure to hold:
/// solved once each a pass, at 4 and 16 substeps, they moved 2.7 and 3.9 cm. So the test asks only that they move 2 cm. Each step
/// parts the split from the exact solve by at most 0.53 µm and 3.2e-5 m/s
/// ([`the_split_parts_from_the_exact_solve_by_a_bounded_amount_each_step`], measured), and a parted velocity is
/// carried: over 20 steps, at most 20 × 1 µm + (1 + 2 + … + 20) × 4e-5 m/s × 1/60 s = 160 µm. The heavier boom's
/// block once rested on the beam its boom hangs from, which held the two within 3 µm; a body welded to a link no
/// longer touches the link's parent (decisions §155), and the boom swings free. The see-saw is a chaotic pendulum:
/// past that the two solves' orders of rounding grow, so the comparison was once made at 1 s within 10 µm and passed
/// or failed by where the swing had carried a change of rounding (decisions §26, #76). A sticking seal holds its rod
/// where its velocity takes it (`kn-constraint`, `project.rs`, round 22): the two solves part once by a sticking
/// substep's `½ α h²` where one reads the seal's impulse a rounding inside its bound and the other at it (3.5 µm, the
/// fifth sixtieth). A slipping seal moves its rod over the substep's mean rate (`project.rs`, plan 1.25), a correction
/// of some 10 µm a step that the branches' blocks each make once, so its push on the beam is not answered: the two part
/// by 0.29 mm in the third of a second (measured), where both stand 6 mm from the same see-saw at 64 substeps. Within
/// 0.5 mm.
#[test]
fn light_branches_solved_apart_move_as_the_whole_tree_solved_at_once() {
    let (split, exact) = (see_saw(true), see_saw(false));
    let moved = exact.iter().zip(see_saw_start()).map(|(a, b)| (*a - b).length()).fold(0.0, f64::max);
    assert!(moved > 0.02, "the booms barely moved ({moved} m): nothing to compare");
    for (i, (a, b)) in split.iter().zip(&exact).enumerate() {
        assert!((*a - *b).length() < 5e-4, "body {i}: {} m apart", (*a - *b).length());
    }
}

/// The bodies' positions before any step.
fn see_saw_start() -> Vec<DVec3> {
    let (w, bodies) = see_saw_world(false, 300.0);
    bodies.iter().map(|&b| w.pose(b).unwrap().position).collect()
}

/// The split's own error, free of chaos (#76): the see-saw is stepped 2 s with the exact solve, and at every step a
/// copy of that state is stepped once with the split. Both start from the same state, so what parts them is the
/// coupling the split leaves after its pass, not a change of rounding carried along a chaotic swing. The seals hold
/// no friction here: a seal's stick or slip is a decision the two solves may take a rounding apart, at most one
/// step's friction impulse (`300 N × h` on a 1.8 kg rod, 0.7 m/s; measured 0.28 m/s once in 2 s with the booms
/// swinging free), which [`light_branches_solved_apart_move_as_the_whole_tree_solved_at_once`] covers. Over 480
/// steps, in which the booms swing to 2 m/s, the most one step parts the two is 0.4 µm and 8.4e-5 m/s (measured), with no
/// growth over the run: within 2 µm and 1e-4 m/s.
#[test]
fn the_split_parts_from_the_exact_solve_by_a_bounded_amount_each_step() {
    let (mut w, bodies) = see_saw_world(false, 0.0);
    let (mut far, mut fast, mut moved) = (0.0_f64, 0.0_f64, 0.0_f64);
    for _ in 0..480 {
        let mut split = w.clone();
        split.settings.branch_blocks = true;
        w.step();
        split.step();
        for &b in &bodies {
            far = far.max((w.pose(b).unwrap().position - split.pose(b).unwrap().position).length());
            fast = fast.max((w.velocity(b).unwrap().0 - split.velocity(b).unwrap().0).length());
            moved = moved.max(w.velocity(b).unwrap().0.length());
        }
    }
    assert!(moved > 1.0, "the booms barely moved ({moved} m/s): nothing to compare");
    assert!(far < 2e-6, "one step parted the split from the exact solve by {far} m");
    assert!(fast < 1e-4, "one step parted the split from the exact solve by {fast} m/s");
}

/// The first boom's load starts 97 mm in the beam that its hinge and cylinder stand on: a contact that moves next to
/// nothing, as a push there moves the load by a thousandth of what it would move the bare arm, and the loop and the cylinder
/// take the rest back. Solved in eight turns, each against the other's last answer, contacts and joints stood 0.4 m/s apart
/// at the end, and in two seconds the load sank 27 cm in, all but through the beam; with the joints' answer in the contacts'
/// matrix it is pushed out, step by step (decisions §1355).
#[test]
fn a_load_on_the_beam_its_boom_stands_on_is_borne() {
    let (mut w, bodies) = see_saw_world(false, 300.0);
    let depth = |w: &mut World| w.deepest_overlap_among(&bodies).map_or(0.0, |(.., depth)| depth.value());
    let (start, mut last) = (0.0967, f64::INFINITY);
    for _ in 0..240 {
        w.step();
        let now = depth(&mut w);
        assert!(now < last + 1e-5, "it sank from {last} m to {now} m");
        last = now;
    }
    assert!(last < start - 0.03, "it still stands {last} m in the beam");
}

/// Review of round 7, finding 2: a block that reaches across trees changes a tree no contact touched. A 4 t beam
/// on a hinge 3 m up, clear of everything (its tree has no contact), carries two 78 kg steel arms on hinges with 5 N·m
/// of friction: the left hangs down and is pinned by a ball joint to a 51 kg aluminium column standing on the ground
/// (its contact moves the column); the right sticks out level and rests on its stop. The left arm's rows and the
/// column's pin form the first block; the right arm's stop and friction a later one. In the relaxing pass the first
/// block's impulse moves the beam, so the second must be solved again from the velocities it left. Stepped 1 s: every
/// body's position, and the fastest the right arm turned on its stop at a step's end, with its angle then.
fn arms_on_a_beam(branches: bool) -> (Vec<DVec3>, f64, f64) {
    arms_on_a_beam_with(branches, false)
}

/// [`arms_on_a_beam`], or with `hung` the right arm hung straight down from its hinge, held by its friction alone
/// with no stop: its block then holds no stop row, which the relaxing pass re-solves whatever it touched, so only the
/// cross-tree propagation of a stale block solves it again (the round 20 review, finding 5).
fn arms_on_a_beam_with(branches: bool, hung: bool) -> (Vec<DVec3>, f64, f64) {
    let mut w = World::new(Settings { branch_blocks: branches, ..Settings::default() });
    let steel = |w: &mut World, size: DVec3, at: DVec3| {
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(at))).unwrap()
    };
    let ground = Shape::cuboid(DVec3::new(20.0, 0.2, 20.0));
    w.add_body(&BodyDesc::fixed(ground, Material::STEEL, Pose::at(DVec3::Y * -0.1))).unwrap();
    let hub = DVec3::Y * 3.0;
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(hub))).unwrap();
    let beam = steel(&mut w, DVec3::new(4.0, 0.25, 0.5), hub);
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, beam, hub, DVec3::Z);
    w.add_joint(post, beam, &d).unwrap();
    let friction = JointFriction { torque: kn_units::NewtonMeters::new(5.0), ..JointFriction::default() };
    let hanging = steel(&mut w, DVec3::new(0.1, 1.0, 0.1), DVec3::new(-2.05, 2.5, 0.0));
    let mut d =
        joint_here(&w, JointKind::Hinge { limits: None }, beam, hanging, DVec3::new(-2.05, 2.95, 0.0), DVec3::Z);
    d.friction = friction;
    w.add_joint(beam, hanging, &d).unwrap();
    let (size, at, limits) = if hung {
        (DVec3::new(0.1, 1.0, 0.1), DVec3::new(2.05, 2.5, 0.0), None)
    } else {
        let stop = [kn_units::Radians::new(0.0), kn_units::Radians::new(0.5)];
        (DVec3::new(1.0, 0.1, 0.1), DVec3::new(2.55, 3.0, 0.0), Some(stop))
    };
    let level = steel(&mut w, size, at);
    let mut d = joint_here(&w, JointKind::Hinge { limits }, beam, level, DVec3::new(2.05, 3.0, 0.0), DVec3::Z);
    d.friction = friction;
    let on_stop = w.add_joint(beam, level, &d).unwrap();
    let column_shape = Shape::cuboid(DVec3::new(0.1, 1.95, 0.1));
    let column_at = DVec3::new(-2.05, 0.975, 0.0);
    let column = w.add_body(&BodyDesc::dynamic(column_shape, Material::ALUMINIUM, Pose::at(column_at))).unwrap();
    let d = joint_here(&w, JointKind::Ball, column, hanging, DVec3::new(-2.05, 2.0, 0.0), DVec3::Z);
    w.add_joint(column, hanging, &d).unwrap();
    let bodies = [beam, hanging, level, column];
    let (mut fastest, mut angle) = (0.0_f64, 0.0);
    for _ in 0..60 {
        sixtieth(&mut w);
        if let Some(crate::JointMotion::Turning { angle: a, rate }) = w.joint_motion(on_stop) {
            fastest = fastest.max(rate.value().abs());
            angle = a.value();
        }
    }
    (bodies.iter().map(|&b| w.pose(b).unwrap().position).collect(), fastest, angle)
}

/// The stop is solved again after the pin's block moves the beam: the arm rests on its stop in the split solve as in
/// the exact one, its rate under 1e-9 rad/s in both (measured 3.2e-10 and 3.5e-10). Before the fix, which kept the
/// stop's biased answer, the split turned it 37 % faster than the exact solve; and until the relaxing pass read a
/// stop's gap where the positions had moved (the round 19 review, finding 1), both turned it at its stop, at the rate
/// the move needed to land on it, which this test compared. The bodies stand within 50 µm of the exact solve's places
/// after 1 s (measured 19.6 µm: the arms couple through the beam, 2 % of its mass each, and the split takes that
/// coupling a block at a time).
#[test]
fn a_block_across_trees_leaves_the_later_branch_blocks_solved_again() {
    let ((split, split_rate, _), (exact, exact_rate, angle)) = (arms_on_a_beam(true), arms_on_a_beam(false));
    assert!(angle.abs() < 1e-9, "the arm left its stop: {angle} rad");
    assert!(split_rate < 1e-9 && exact_rate < 1e-9, "on its stop: {split_rate} rad/s, exact {exact_rate} rad/s");
    for (i, (a, b)) in split.iter().zip(&exact).enumerate() {
        assert!((*a - *b).length() < 5e-5, "body {i}: {} m apart", (*a - *b).length());
    }
}

/// The same rig with the right arm hanging from its hinge on its 5 N·m of friction, no stop: the first block's impulse
/// moves the beam, and the arm's friction block, a later one on the same tree, must be solved again from what it left.
/// The split and exact solves agree: the bodies within 50 µm after 1 s (measured 0.14 µm) and the arm's fastest turn on
/// its hinge within 1e-6 rad/s of the exact solve's (6.28e-9 and 6.29e-9 rad/s). With a solved block no longer marking
/// its trees touched, the split turned it at 1.19e-4 rad/s.
#[test]
fn a_block_across_trees_solves_a_later_friction_block_again() {
    let ((split, split_rate, _), (exact, exact_rate, _)) =
        (arms_on_a_beam_with(true, true), arms_on_a_beam_with(false, true));
    assert!((split_rate - exact_rate).abs() < 1e-6, "the arm turned at {split_rate} rad/s, exact {exact_rate}");
    for (i, (a, b)) in split.iter().zip(&exact).enumerate() {
        assert!((*a - *b).length() < 5e-5, "body {i}: {} m apart", (*a - *b).length());
    }
}

/// A 1 t chassis on three springs and a 20 kg hub hinged to it on a fourth (each spring an external row, as a tyre's
/// support is): the hub is a light branch, and its row brings the ground's push into the tree from outside it. At rest
/// every spring's rate is zero and the four forces carry the whole weight about the centre of mass (statics). Solved
/// apart, the hub's block left the chassis a steady false rate the next substep's biased pass cancelled: the rows read
/// 1.2 mm/s and 0.66 mm/s with the bodies still, and a braked car on a slope crept on it (#125).
#[test]
fn a_spring_on_a_light_branch_leaves_its_tree_at_rest() {
    use crate::{ExternalKind, RowSide};
    let g = 9.81;
    let mut w = World::new(Settings { gravity: DVec3::new(0.0, -g, 0.0), ..Settings::default() });
    let block = |kg: f64, size: DVec3| Material {
        density: kn_units::KilogramsPerCubicMeter::new(kg / (size.x * size.y * size.z)),
        ..Material::STEEL
    };
    let (body, wheel) = (DVec3::new(4.0, 0.5, 1.6), DVec3::splat(0.3));
    let chassis = w.add_body(&BodyDesc::dynamic(Shape::cuboid(body), block(1000.0, body), Pose::at(DVec3::Y))).unwrap();
    let hub_at = DVec3::new(1.4, 0.3, 0.8);
    let hub = w.add_body(&BodyDesc::dynamic(Shape::cuboid(wheel), block(20.0, wheel), Pose::at(hub_at))).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, chassis, hub, hub_at, DVec3::Z);
    w.add_joint(chassis, hub, &d).unwrap();
    // Each spring a quarter of the weight's, critically damped on a quarter of the mass.
    let (k, quarter) = (2e5, 1020.0 / 4.0);
    let spring = ExternalKind::Compliant {
        stiffness: k,
        damping: 2.0 * f64::sqrt(k * quarter),
        position: 0.0,
        least: 0.0,
        most: f64::INFINITY,
    };
    let up = |body, point| RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO };
    let feet = [DVec3::new(-1.4, 0.75, -0.8), DVec3::new(-1.4, 0.75, 0.8), DVec3::new(1.4, 0.75, -0.8)];
    let mut rows = vec![w.add_external_row(&[up(hub, hub_at)], spring).unwrap()];
    rows.extend(feet.iter().map(|&p| w.add_external_row(&[up(chassis, p)], spring).unwrap()));
    // Kept awake (`World::wake`), so the rest it reaches is the solve's and not sleep's.
    for _ in 0..960 {
        w.wake(chassis);
        w.step();
    }
    let rates: Vec<f64> = rows.iter().map(|&r| w.external_row_rate(r).unwrap()).collect();
    let forces: Vec<f64> = rows.iter().map(|&r| w.external_row_force(r).unwrap()).collect();
    let (v, om) = w.velocity(chassis).unwrap();
    let hub_v = w.velocity(hub).unwrap().0;
    assert!(rates.iter().all(|r| r.abs() < 1e-9), "spring rates {rates:?} m/s at rest");
    // Only the vertical motions are held (the springs push up and nothing holds the tree sideways or about the vertical).
    let held = [v.y, om.x, om.z, hub_v.y];
    assert!(held.iter().all(|x| x.abs() < 1e-9), "chassis {v} {om}, hub {hub_v} at rest");
    let weight = 1020.0 * g;
    let total: f64 = forces.iter().sum();
    assert!((total - weight).abs() < 1e-6 * weight, "springs carry {total} N of {weight} N");
    // Their moments about the centre of mass balance, each spring at where its point now is.
    let (frame, hub_now) = (w.pose(chassis).unwrap(), w.pose(hub).unwrap().position);
    let centre = (frame.position * 1000.0 + hub_now * 20.0) / 1020.0;
    let at = std::iter::once(hub_now).chain(feet.iter().map(|&p| frame.transform_point(p - DVec3::Y)));
    let moment: DVec3 = at.zip(&forces).map(|(p, &f)| (p - centre).cross(DVec3::Y * f)).sum();
    assert!(moment.x.abs() < 1e-6 * weight && moment.z.abs() < 1e-6 * weight, "moment {moment} N m about the centre");
}

/// A 100 kg trunk that nothing holds turns with two 20 kg arms out to its sides, each on a stop of its own: every push of one
/// stop moves the trunk and so the other's arm, and no contact stands beside them to take turns with. At every step of a second the
/// split's answer is the exact one's within 1e-6 m/s (decisions §1384; solved once each the two stood 0.22 m/s apart).
#[test]
fn light_branches_that_nothing_touches_agree() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, branch_blocks: false, ..Settings::default() });
    let block = |kg: f64, size: DVec3| Material {
        density: kn_units::KilogramsPerCubicMeter::new(kg / (size.x * size.y * size.z)),
        ..Material::STEEL
    };
    let mut add = |kg: f64, size: DVec3, x: f64| {
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), block(kg, size), Pose::at(DVec3::X * x))).unwrap()
    };
    let bodies = [
        add(100.0, DVec3::new(0.4, 0.6, 0.3), 0.0),
        add(20.0, DVec3::new(0.8, 0.1, 0.1), 0.65),
        add(20.0, DVec3::new(0.8, 0.1, 0.1), -0.65),
    ];
    let [trunk, arms @ ..] = bodies;
    let limits = Some([-0.02, 0.02].map(kn_units::Radians::new));
    for (arm, x) in arms.into_iter().zip([0.25, -0.25]) {
        let d = joint_here(&w, JointKind::Hinge { limits }, trunk, arm, DVec3::X * x, DVec3::Z);
        w.add_joint(trunk, arm, &d).unwrap();
    }
    let mut apart = 0.0_f64;
    for step in 0..240 {
        // Pushed to and fro, unevenly.
        let push = if step % 60 < 30 { 400.0 } else { -400.0 };
        w.apply_force(arms[0], DVec3::Y * push, DVec3::X);
        let mut split = w.clone();
        split.settings.branch_blocks = true;
        w.step();
        split.step();
        for &b in &bodies {
            apart = apart.max((w.velocity(b).unwrap().0 - split.velocity(b).unwrap().0).length());
        }
    }

    assert!(apart < 1e-6, "the split's answer stands {apart} m/s from the exact one");
}
