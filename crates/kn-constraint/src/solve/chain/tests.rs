//! The chain cursor and the clusters read every row's velocity as the general way would, to rounding.

use kn_articulation::{JointDesc, JointKind, JointPos, Link, LinkDynamics, Parent, Source, Stage, Tree};
use kn_body::{Pose, Sv};
use kn_math::{DQuat, DVec3};

use super::Chain;
use crate::part::{Part, Trees};

/// The round 18 review's machine, finding 1: a free chassis `R` (link 0), an arm `A` hinged on it (1), a bucket `B`
/// hinged on the arm (2) and a wheel `W` hinged on the chassis (3), moving.
fn machine() -> Tree {
    let hinge = |a: DVec3, b: DVec3, axis: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, a, b, axis);
    let link = |body: usize, parent: Parent, joint: Option<(usize, JointDesc)>, q: JointPos, mass: f64| Link {
        body,
        parent,
        joint,
        q,
        qd: DVec3::new(0.4, 0.0, 0.0) * mass,
        pose: Pose::new(DVec3::new(0.0, 1.0, 0.0), DQuat::from_rotation_y(0.2)),
        mass,
        inertia: DVec3::new(0.2, 0.3, 0.25) * mass,
        force: DVec3::ZERO,
        torque: DVec3::ZERO,
        v: Sv::ZERO,
        dyn_: LinkDynamics::default(),
        rk: Stage::default(),
        riders: Vec::new(),
    };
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
    let mut t =
        Tree { links, root_w: DVec3::new(0.1, -0.2, 0.3), root_v: DVec3::new(2.0, 0.1, 0.0), ..Tree::default() };
    t.forward_kinematics(&[]);
    assert!(t.articulated_body(&[], DVec3::new(0.0, -9.81, 0.0), 1.0 / 240.0));
    t.refresh_velocities();
    t.compute_omega();
    t
}

/// The review's scenario: rows on `B`, `W` and `A` in that order, each one link's, as contacts with the ground come.
/// `B`'s cluster is at `A`, `W`'s at `R` (the chain's up move, `A` left marked, `B`'s impulse deferred below it), and
/// `A`, a child of `R`, joined that cluster and read its velocity without `B`'s impulse through its hinge. Every row
/// reads the velocity the tree has with every impulse before it pushed, to 1e-12 of its size, and the tree ends with
/// the same velocities.
#[test]
fn a_marked_link_is_read_with_the_impulses_deferred_below_it() {
    let mut tree = machine();
    let mut reference = tree.clone();
    let place = [(0_u32, 0_u32)];
    let rows = [
        (2, Sv::new(DVec3::new(0.0, 0.0, 0.3), DVec3::new(-1.0, 12.0, 0.5))),
        (3, Sv::new(DVec3::new(0.2, 0.0, -0.1), DVec3::new(0.5, 30.0, -2.0))),
        (1, Sv::new(DVec3::new(-0.4, 0.1, 0.0), DVec3::new(2.0, 9.0, 1.0))),
    ];
    {
        let mut part = Part {
            h: 1.0 / 240.0,
            bodies: &[],
            statics: &[],
            joints: &[],
            couplings: &[],
            ropes: &[],
            branches: false,
            general_trees: &[0],
            shared_trees: &[],
            trees: Trees::only(&place, vec![(0, &mut tree)]),
            chain: Chain::default(),
        };
        let mut cluster = None;
        for (link, f) in rows {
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
    tree.flush();
    reference.flush();
    for (a, b) in tree.links.iter().zip(&reference.links) {
        let off = (a.v.ang - b.v.ang).length() + (a.v.lin - b.v.lin).length();
        assert!(off <= 1e-12 * (b.v.ang.length() + b.v.lin.length()), "link {}: {:?} against {:?}", a.body, a.v, b.v);
    }
}
