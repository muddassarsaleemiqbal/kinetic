//! A welded lattice: its members are links of one tree, welded by fixed joints, and the welds that close its loops
//! hold identically (`kn-constraint`, `rows.rs`, `rigidly_joined`).

use super::sixtieth;
use kn_math::{DQuat, DVec3};

use super::joint_here;
use crate::{BodyDesc, BodyId, JointId, JointKind, Material, Pose, Shape, World};

/// A batten, its grafting weld, its loop weld, and the chord member that loop weld joins it to.
type Batten = (BodyId, JointId, JointId, BodyId);

/// A two-bay box lattice (four chords of two members, a batten across each face at each bay's far end, and a
/// diagonal across each face), welded at its nodes to a 0.5 t steel head hinged about z to a fixed post. Returns the
/// world, the head, every member, and each batten with its two welds (the first grafts it to its tree, the second
/// closes a loop) and the chord the second joins it to.
fn lattice() -> (World, BodyId, Vec<BodyId>, Vec<Batten>) {
    let mut w = World::default();
    let post =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, Pose::at(DVec3::Y * 5.0)));
    let post = post.unwrap();
    let head_at = DVec3::new(0.6, 5.0, 0.0);
    let head =
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.4, 0.8, 0.8)), Material::STEEL, Pose::at(head_at)));
    let head = head.unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, head, DVec3::new(0.3, 5.0, 0.0), DVec3::Z);
    w.add_joint(post, head, &d).unwrap();
    let corner = [(-0.3, -0.3), (0.3, -0.3), (0.3, 0.3), (-0.3, 0.3)];
    let node = |i: u32, c: usize| DVec3::new(0.8 + 1.2 * f64::from(i), 5.0 + corner[c].0, corner[c].1);
    let mut members = Vec::new();
    let mut member = |w: &mut World, a: DVec3, b: DVec3, side: f64| {
        let d = b - a;
        let turn = DQuat::from_rotation_arc(DVec3::X, d.normalize());
        let shape = Shape::cuboid(DVec3::new(d.length(), side, side));
        let m = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new((a + b) * 0.5, turn))).unwrap();
        w.set_group(m, 1);
        members.push(m);
        m
    };
    w.set_group(head, 1);
    let weld = |w: &mut World, a: BodyId, b: BodyId, at: DVec3| {
        let d = joint_here(w, JointKind::Fixed, a, b, at, DVec3::X);
        w.add_joint(a, b, &d).unwrap()
    };
    let mut chords = vec![Vec::new(); 4];
    for (c, chord) in chords.iter_mut().enumerate() {
        let mut parent = head;
        for i in 0..2 {
            let m = member(&mut w, node(i, c), node(i + 1, c), 0.06);
            weld(&mut w, parent, m, node(i, c));
            chord.push(m);
            parent = m;
        }
    }
    let mut battens = Vec::new();
    for (i, far) in (0..2_usize).zip(1_u32..) {
        for c in 0..4 {
            let c2 = (c + 1) % 4;
            let (here, there) = (chords[c][i], chords[c2][i]);
            let batten = member(&mut w, node(far, c), node(far, c2), 0.03);
            let first = weld(&mut w, here, batten, node(far, c));
            let second = weld(&mut w, there, batten, node(far, c2));
            battens.push((batten, first, second, there));
            let diagonal = member(&mut w, node(far - 1, c), node(far, c2), 0.03);
            weld(&mut w, here, diagonal, node(far - 1, c));
            weld(&mut w, there, diagonal, node(far, c2));
        }
    }
    (w, head, members, battens)
}

/// Each member's pose in the head's frame.
fn in_head(w: &World, head: BodyId, members: &[BodyId]) -> Vec<Pose> {
    let h = w.pose(head).unwrap();
    members.iter().map(|&m| h.inverse().compose(&w.pose(m).unwrap())).collect()
}

/// Released level on its free hinge, the lattice swings down as one rigid body: after 1 s, in which its tip falls
/// metres, every member stands where it stood in the head's frame to 1e-9 m and 1e-9 rad, and its loop welds hold
/// with no rows of their own.
#[test]
fn a_welded_lattice_swings_as_one_rigid_body() {
    let (mut w, head, members, battens) = lattice();
    assert!(battens.iter().all(|&(_, first, second, _)| !w.is_loop(first) && w.is_loop(second)));
    let before = in_head(&w, head, &members);
    let tip = |w: &World| w.pose(*members.last().unwrap()).unwrap().position;
    let start = tip(&w);
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    assert!((tip(&w) - start).length() > 1.0, "the lattice barely swung");
    for (k, (a, b)) in in_head(&w, head, &members).iter().zip(&before).enumerate() {
        let turn = kn_math::rotation_vector(a.rotation.inverse() * b.rotation).length();
        assert!((a.position - b.position).length() < 1e-9 && turn < 1e-9, "member {k} moved in the lattice");
    }
    // Rows of their own would carry a share of the members' weight, however rigid the tree holds them.
    for &(_, _, second, _) in &battens {
        let load = w.joint_load(second).unwrap();
        assert!(load.force.length() + load.moment.length() == 0.0, "a loop weld carries {load:?}");
    }
    assert_eq!(w.faults(), 0);
}

/// A batten whose grafting weld breaks hangs on its other weld, which then has rows of its own: after 1 s it stands
/// within a millimetre of where it stood against the chord that weld joins it to.
#[test]
fn a_loop_weld_holds_once_the_weld_beside_it_breaks() {
    let (mut w, _, _, battens) = lattice();
    let (batten, first, second, held_by) = battens[0];
    assert!(w.is_loop(second));
    let rel = |w: &World| w.pose(held_by).unwrap().inverse().compose(&w.pose(batten).unwrap());
    let before = rel(&w);
    w.break_joint(first.0);
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    assert!((rel(&w).position - before.position).length() < 1e-3, "the batten fell away");
    assert_eq!(w.faults(), 0);
}

/// A loop weld that a new weld makes rigid carries nothing from then on (the round 9 review, finding 3). A beam
/// hinged to a post carries a block through a loop weld to a second block welded to it, a free body; then the beam is
/// welded to that free body, which grafts it onto the beam's tree, and the loop weld joins two links of one rigid
/// part, so it has no rows. Its kept impulse was never cleared: its load read the last step's 1 kN for good, and the
/// trees held it as a force through every free motion.
#[test]
fn a_loop_weld_made_rigid_by_a_new_weld_carries_nothing() {
    let mut w = World::default();
    let post =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * 2.0)));
    let post = post.unwrap();
    let beam = Shape::cuboid(DVec3::new(1.0, 0.1, 0.1));
    let a = w.add_body(&BodyDesc::dynamic(beam, Material::STEEL, Pose::at(DVec3::new(0.6, 2.0, 0.0)))).unwrap();
    let block = Shape::cuboid(DVec3::splat(0.2));
    let b = w.add_body(&BodyDesc::dynamic(block, Material::STEEL, Pose::at(DVec3::new(1.3, 2.0, 0.0)))).unwrap();
    let c = w.add_body(&BodyDesc::dynamic(block, Material::STEEL, Pose::at(DVec3::new(1.3, 1.8, 0.0)))).unwrap();
    for body in [a, b, c] {
        w.set_group(body, 1);
    }
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, post, a, DVec3::new(0.1, 2.0, 0.0), DVec3::Z);
    w.add_joint(post, a, &hinge).unwrap();
    let bc = joint_here(&w, JointKind::Fixed, b, c, DVec3::new(1.3, 1.9, 0.0), DVec3::X);
    w.add_joint(b, c, &bc).unwrap();
    let ac = joint_here(&w, JointKind::Fixed, a, c, DVec3::new(1.2, 1.9, 0.0), DVec3::X);
    let looped = w.add_joint(a, c, &ac).unwrap();
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let carried = w.joint_load(looped).unwrap().force.length();
    assert!(carried > 100.0, "the loop weld carried only {carried} N before");
    let ab = joint_here(&w, JointKind::Fixed, a, b, w.pose(b).unwrap().position, DVec3::X);
    w.add_joint(a, b, &ab).unwrap();
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let load = w.joint_load(looped).unwrap();
    assert!(load.force.length() + load.moment.length() < 1e-9, "the rigid loop weld still reads {load:?}");
}

/// The world's size as its solvers see it: a box with a block welded to it is one moving part, a third body hinged
/// to the box another, and a fourth welded to a static post none; the hinge is the one real joint.
#[test]
fn moving_parts_count_welded_bodies_once() {
    let mut w = World::default();
    let post =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * 5.0)));
    let post = post.unwrap();
    let cube = Shape::cuboid(DVec3::splat(0.2));
    let at = |x: f64| Pose::at(DVec3::new(x, 5.0, 0.0));
    let [a, b, c, d] =
        [1.0, 1.2, 1.4, 0.2].map(|x| w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, at(x))).unwrap());
    let weld = |w: &World, p, q, x: f64| joint_here(w, JointKind::Fixed, p, q, DVec3::new(x, 5.0, 0.0), DVec3::X);
    let ab = weld(&w, a, b, 1.1);
    w.add_joint(a, b, &ab).unwrap();
    let bc = joint_here(&w, JointKind::Hinge { limits: None }, b, c, DVec3::new(1.3, 5.0, 0.0), DVec3::Z);
    w.add_joint(b, c, &bc).unwrap();
    let pd = weld(&w, post, d, 0.1);
    w.add_joint(post, d, &pd).unwrap();
    assert_eq!(w.moving_parts(), (2, 1));
}
