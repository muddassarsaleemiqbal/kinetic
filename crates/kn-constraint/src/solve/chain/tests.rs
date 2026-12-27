//! The chain cursor and the clusters read every row's velocity as the general way would, to rounding.

use kn_articulation::{JointDesc, JointKind, JointPos, Link, LinkDynamics, Parent, Source, Stage, Tree};
use kn_body::{Pose, Sv};
use kn_math::{DQuat, DVec3};

use super::super::Soft;
use super::Chain;
use crate::part::{Part, Trees};
use crate::rows::{Kind, NO_FAST, Owner, Row, Side};

/// The round 18 review's machine, finding 1: a free chassis `R` (link 0), an arm `A` hinged on it (1), a bucket `B`
/// hinged on the arm (2) and a wheel `W` hinged on the chassis (3), moving.
fn hinge(a: DVec3, b: DVec3, axis: DVec3) -> JointDesc {
    JointDesc::new(JointKind::Hinge { limits: None }, a, b, axis)
}

/// A link of a test tree, moving.
fn link(body: usize, parent: Parent, joint: Option<(usize, JointDesc)>, q: JointPos, mass: f64) -> Link {
    Link {
        body,
        parent,
        joint,
        q,
        qd: DVec3::new(0.4, 0.0, 0.0) * mass,
        pose: Pose::new(DVec3::new(0.0, 1.0, 0.0), DQuat::from_rotation_y(0.2)),
        mass,
        inertia: DVec3::new(0.2, 0.3, 0.25) * mass,
        added: kn_body::Si::ZERO,
        damping: kn_body::Si::ZERO,
        force: DVec3::ZERO,
        torque: DVec3::ZERO,
        v: Sv::ZERO,
        dyn_: LinkDynamics::default(),
        rk: Stage::default(),
        riders: Vec::new(),
        slide: None,
    }
}

/// A free tree of `links`, moving, its substep's articulated quantities found.
fn moving(links: Vec<Link>) -> Tree {
    let mut t =
        Tree { links, root_w: DVec3::new(0.1, -0.2, 0.3), root_v: DVec3::new(2.0, 0.1, 0.0), ..Tree::default() };
    t.forward_kinematics(&[]);
    assert!(t.articulated_body(&[], DVec3::new(0.0, -9.81, 0.0), 1.0 / 240.0));
    t.refresh_velocities();
    t.compute_omega();
    t
}

fn machine() -> Tree {
    let links = vec![
        link(0, Parent::Free, None, JointPos::None, 40.0),
        link(
            1,
            Parent::Link(0),
            Some((0, hinge(DVec3::new(1.0, 0.3, 0.0), DVec3::new(-0.6, 0.0, 0.0), DVec3::Z))),
            JointPos::Angle(0.4),
            6.0,
        ),
        link(
            2,
            Parent::Link(1),
            Some((1, hinge(DVec3::new(0.6, 0.0, 0.0), DVec3::new(-0.2, 0.1, 0.0), DVec3::Z))),
            JointPos::Angle(-0.9),
            2.0,
        ),
        link(
            3,
            Parent::Link(0),
            Some((2, hinge(DVec3::new(-0.8, -0.4, 0.5), DVec3::ZERO, DVec3::new(0.1, 0.0, 1.0)))),
            JointPos::Angle(0.0),
            3.0,
        ),
    ];
    moving(links)
}

/// The review's scenario: rows on `B`, `W` and `A` in that order, each one link's, as contacts with the ground come.
/// `B`'s cluster is at `A`, `W`'s at `R` (the chain's up move, `A` left marked, `B`'s impulse deferred below it), and
/// `A`, a child of `R`, joined that cluster and read its velocity without `B`'s impulse through its hinge. Every row
/// reads the velocity the tree has with every impulse before it pushed, to 1e-12 of its size, and the tree ends with
/// the same velocities.
#[test]
fn a_marked_link_is_read_with_the_impulses_deferred_below_it() {
    let rows = [
        (2, Sv::new(DVec3::new(0.0, 0.0, 0.3), DVec3::new(-1.0, 12.0, 0.5))),
        (3, Sv::new(DVec3::new(0.2, 0.0, -0.1), DVec3::new(0.5, 30.0, -2.0))),
        (1, Sv::new(DVec3::new(-0.4, 0.1, 0.0), DVec3::new(2.0, 9.0, 1.0))),
    ];
    reads_match(machine(), &rows);
}

/// The round 19 review, finding 7: an arm `A` (link 1) on a free root `R` (0) with `n` children (2 on), a row on
/// each child in turn, the first with a transverse impulse, then one on `A`. With eight children the cluster at `A`
/// is full, so `A`'s own row ends it and starts one at `R`, whose read is the chain's up move, leaving `A` marked;
/// that new cluster took `A` without asking whether it fits, and read it without its children's impulses through its
/// hinge. Every row reads the tree's velocity to 1e-12, with eight children and with seven.
#[test]
fn a_full_clusters_handle_is_read_with_its_childrens_impulses() {
    for n in [7, 8] {
        let mut links = vec![
            link(0, Parent::Free, None, JointPos::None, 40.0),
            link(
                1,
                Parent::Link(0),
                Some((0, hinge(DVec3::X, DVec3::NEG_X * 0.6, DVec3::Z))),
                JointPos::Angle(0.4),
                6.0,
            ),
        ];
        for k in 0..n {
            let at = DVec3::new(0.5, 0.1 * f64::from(u32::try_from(k).unwrap()), 0.2);
            let axis = DVec3::new(0.1, 0.0, 1.0);
            links.push(link(
                2 + k,
                Parent::Link(1),
                Some((1 + k, hinge(at, DVec3::ZERO, axis))),
                JointPos::Angle(0.1),
                1.0,
            ));
        }
        let mut rows: Vec<(usize, Sv)> = (0..n)
            .map(|k| (2 + k, Sv::new(DVec3::ZERO, DVec3::new(0.0, 5.0 + f64::from(u32::try_from(k).unwrap()), 0.0))))
            .collect();
        if let Some(first) = rows.first_mut() {
            first.1 = Sv::new(DVec3::new(0.1, 0.0, 0.2), DVec3::new(3.0, 5.0, -2.0));
        }
        rows.push((1, Sv::new(DVec3::new(-0.4, 0.1, 0.0), DVec3::new(2.0, 9.0, 1.0))));
        reads_match(moving(links), &rows);
    }
}

/// The machine's links pushed one after another by the rows' own matrix (`near.rs`): each row reads the velocity the tree
/// has with every push before it, to 1e-12 of its size, and given them all at once the tree ends with the same velocities.
#[test]
fn rows_on_their_own_matrix_read_what_the_tree_would() {
    let mut tree = machine();
    let mut reference = tree.clone();
    let pushes = [(2, 0.3, 12.0), (3, -0.1, 30.0), (1, 0.4, -9.0), (0, 0.0, 5.0), (2, -0.6, 3.0)];
    let mut rows = pushes.map(|(link, turn, push)| Row {
        sides: [
            Side::Body {
                body: link,
                tree: 0,
                link,
                j: Sv::new(DVec3::new(turn, 0.1, turn), DVec3::new(0.2, push, 0.5)),
            },
            Side::Still,
            Side::Still,
        ],
        kind: Kind::Equality,
        owner: Owner::Coupling(0),
        c: 0.0,
        mass: 0.0,
        share: 1.0,
        fast: NO_FAST,
        lambda: 0.0,
        held: 0.0,
    });
    {
        let place = [(0_u32, 0_u32)];
        let mut part = part(&place, &mut tree);
        let mut near = part.near(&mut rows, (0, &[], &[]), (Soft::RIGID, false), None).unwrap();
        let _ = part.read_near(&rows, &mut near);
        for (i, row) in rows.iter().enumerate() {
            let Side::Body { link, j, .. } = row.sides[0] else { unreachable!() };
            let exact = reference.velocity_at(link).0.dot(j);
            assert!(
                (near.velocity(i) - exact).abs() <= 1e-12 * exact.abs().max(1.0),
                "{} for {exact}",
                near.velocity(i)
            );
            near.push(i, 0.5);
            reference.push_impulse(&[Source::Link(link, j * 0.5)]);
        }
        part.give_near(&rows, &near);
    }
    same_motion(tree, reference);
}

/// A part of one tree.
fn part<'a>(place: &'a [(u32, u32)], tree: &'a mut Tree) -> Part<'a> {
    Part {
        h: 1.0 / 240.0,
        contact_hertz: 30.0,
        bodies: &[],
        statics: &[],
        joints: &[],
        externals: &[],
        couplings: &[],
        ropes: &[],
        branches: false,
        contact_sweeps: 1,
        lone: Box::leak(Box::default()),
        is_general: &[true],
        shared_trees: &[],
        trees: Trees::only(place, vec![(0, tree)]),
        chain: Chain::default(),
        sprung: Vec::new(),
        rubs: Vec::new(),
    }
}

/// Both trees, their pushes taken in, move alike to 1e-12.
fn same_motion(mut tree: Tree, mut reference: Tree) {
    tree.flush();
    reference.flush();
    for (a, b) in tree.links.iter().zip(&reference.links) {
        let off = (a.v.ang - b.v.ang).length() + (a.v.lin - b.v.lin).length();
        assert!(off <= 1e-12 * (b.v.ang.length() + b.v.lin.length()), "link {}: {:?} against {:?}", a.body, a.v, b.v);
    }
}

/// Rows each on one link, in order, through the clusters and the chain: every row reads the velocity the tree has
/// with every impulse before it pushed, to 1e-12 of its size, and the tree ends with the same velocities.
fn reads_match(mut tree: Tree, rows: &[(usize, Sv)]) {
    let mut reference = tree.clone();
    let place = [(0_u32, 0_u32)];
    {
        let mut part = part(&place, &mut tree);
        let mut cluster = None;
        for &(link, f) in rows {
            let slot = part.join_cluster(&mut cluster, Some((0, link, Sv::ZERO)), false).unwrap();
            let read = part.cluster_velocity(cluster.as_ref().unwrap(), slot);
            let (exact, _) = reference.velocity_at(link);
            let off = (read.ang - exact.ang).length() + (read.lin - exact.lin).length();
            let size = exact.ang.length() + exact.lin.length();
            assert!(off <= 1e-12 * size, "link {link} read {read:?}, the tree's velocity {exact:?}");
            part.cluster_apply(cluster.as_mut().unwrap(), slot, f);
            reference.push_impulse(&[Source::Link(link, f)]);
        }
        part.end_cluster(&mut cluster);
        part.chain_commit();
    }
    same_motion(tree, reference);
}
