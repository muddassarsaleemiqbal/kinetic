//! The response along paths must be the whole tree's response, to rounding.

use kn_body::{Pose, Sv};
use kn_math::{DQuat, DVec3};

use crate::{JointDesc, JointKind, JointPos, Link, LinkDynamics, Parent, Source, Stage, Tree};

/// A free root with two branches: hinges, a slider and ball joints, at various angles.
pub(crate) fn branched() -> Tree {
    branched_with(None)
}

/// [`branched`] with its second branch hung from the root by a bushing, not a ball (`slide.rs`), its slide moving.
pub(crate) fn bushed() -> Tree {
    use kn_units::{NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter};
    let b = crate::Bushing {
        linear: [2e3, 5e3, 1e4].map(NewtonsPerMeter::new),
        linear_damping: [30.0, 40.0, 50.0].map(NewtonSecondsPerMeter::new),
        angular: [100.0, 200.0, 300.0].map(NewtonMetersPerRadian::new),
        angular_damping: [1.0, 2.0, 3.0].map(NewtonMeterSecondsPerRadian::new),
        snubber: crate::Snubber::default(),
    };
    branched_with(Some(b))
}

/// [`branched`], its second branch's root joint a bushing `bushing` if given.
fn branched_with(bushing: Option<crate::Bushing>) -> Tree {
    // (parent, kind, anchor in parent, anchor in child, axis)
    let joints: [(usize, JointKind, DVec3, DVec3, DVec3); 7] = [
        (0, JointKind::Hinge { limits: None }, DVec3::new(0.5, 0.0, 0.0), DVec3::new(-0.4, 0.0, 0.0), DVec3::Z),
        (1, JointKind::Ball, DVec3::new(0.4, 0.0, 0.0), DVec3::new(-0.3, 0.0, 0.0), DVec3::X),
        (2, JointKind::Slider { limits: None }, DVec3::new(0.3, 0.1, 0.0), DVec3::ZERO, DVec3::new(1.0, 1.0, 0.0)),
        (
            0,
            bushing.map_or(JointKind::Ball, JointKind::Bushing),
            DVec3::new(-0.5, 0.0, 0.2),
            DVec3::new(0.0, 0.3, 0.0),
            DVec3::Y,
        ),
        (4, JointKind::Hinge { limits: None }, DVec3::new(0.0, -0.3, 0.0), DVec3::new(0.0, 0.2, 0.0), DVec3::X),
        (5, JointKind::Fixed, DVec3::new(0.0, -0.2, 0.0), DVec3::new(0.0, 0.1, 0.0), DVec3::Y),
        (4, JointKind::Hinge { limits: None }, DVec3::new(0.1, 0.0, 0.0), DVec3::new(-0.2, 0.0, 0.0), DVec3::Y),
    ];
    let link = |body: usize, parent: Parent, joint: Option<(usize, JointDesc)>, q: JointPos| Link {
        body,
        parent,
        joint,
        q,
        qd: DVec3::new(0.3, -0.2, 0.1) * f(body),
        pose: Pose::new(DVec3::new(0.0, 2.0, 0.0), DQuat::from_rotation_y(0.3)),
        mass: 1.0 + f(body),
        inertia: DVec3::new(0.1, 0.2, 0.3) * (1.0 + f(body)),
        added: kn_body::Si::ZERO,
        damping: kn_body::Si::ZERO,
        force: DVec3::ZERO,
        torque: DVec3::ZERO,
        v: Sv::ZERO,
        dyn_: LinkDynamics::default(),
        rk: Stage::default(),
        riders: Vec::new(),
        slide: None,
    };
    let mut links = vec![link(0, Parent::Free, None, JointPos::None)];
    for (k, (parent, kind, a, b, axis)) in joints.into_iter().enumerate() {
        let q = match kind {
            JointKind::Hinge { .. } => JointPos::Angle(0.2 * f(k)),
            JointKind::Slider { .. } => JointPos::Travel(0.05),
            JointKind::Ball => JointPos::Rot(DQuat::from_rotation_z(0.3)),
            JointKind::Fixed | JointKind::Pin { .. } | JointKind::Socket { .. } => JointPos::None,
            JointKind::Bushing(_) => {
                JointPos::Bushing { travel: DVec3::new(0.01, -0.02, 0.03), rot: DQuat::from_rotation_z(0.3) }
            }
        };
        let mut l = link(k + 1, Parent::Link(parent), Some((k, JointDesc::new(kind, a, b, axis))), q);
        if matches!(kind, JointKind::Bushing(_)) {
            l.slide = Some(Box::new(crate::Slide::moving(DVec3::new(0.2, -0.1, 0.3))));
            l.qd = DVec3::new(0.3, 0.1, -0.2);
        }
        links.push(l);
    }
    let mut t =
        Tree { links, root_w: DVec3::new(0.1, 0.2, -0.3), root_v: DVec3::new(1.0, 0.0, 0.5), ..Tree::default() };
    t.forward_kinematics(&[]);
    assert!(t.articulated_body(&[], DVec3::new(0.0, -9.81, 0.0), 1.0 / 240.0));
    t.refresh_velocities();
    t
}

/// A small index as a float.
fn f(i: usize) -> f64 {
    f64::from(u32::try_from(i).unwrap_or(0))
}

fn sources() -> Vec<Source> {
    vec![
        Source::Link(3, Sv::new(DVec3::new(0.1, 0.0, 0.3), DVec3::new(2.0, -1.0, 0.5))),
        Source::Joint(5, DVec3::new(0.7, 0.0, 0.0)),
        Source::Link(6, Sv::new(DVec3::ZERO, DVec3::new(0.0, 3.0, 0.0))),
        Source::Link(2, Sv::new(DVec3::new(0.0, 0.2, 0.0), DVec3::new(-1.0, 0.0, 0.0))),
        Source::Joint(4, DVec3::new(0.1, -0.2, 0.3)),
        Source::Link(7, Sv::new(DVec3::new(0.0, 0.0, 0.4), DVec3::new(0.5, 0.5, 0.0))),
    ]
}

fn close(a: Sv, b: Sv) -> bool {
    let d = a - b;
    d.lin.length() + d.ang.length() <= 1e-12 * (1.0 + a.lin.length() + a.ang.length())
}

#[test]
fn pushed_impulses_give_the_whole_trees_response() {
    for tree in [branched(), bushed()] {
        pushed_impulses_give_the_whole_trees_response_on(tree);
    }
}

fn pushed_impulses_give_the_whole_trees_response_on(tree: Tree) {
    let mut whole = tree;
    let mut lazy = whole.clone();
    for s in sources() {
        whole.apply(&[s]);
        lazy.push_impulse(&[s]);
    }
    // Read along their paths before the flush, then every link after it.
    for k in 0..whole.links.len() {
        let (v, qd) = lazy.velocity_at(k);
        assert!(close(v, whole.links[k].v), "link {k} read {v:?} against {:?}", whole.links[k].v);
        assert!((qd - whole.links[k].qd).length() <= 1e-12 * (1.0 + qd.length()), "link {k}'s rate");
    }
    lazy.flush();
    assert!(!lazy.is_pending());
    assert!(close(lazy.root_sv, whole.root_sv));
    for (a, b) in lazy.links.iter().zip(&whole.links) {
        assert!(close(a.v, b.v) && (a.qd - b.qd).length() <= 1e-12 * (1.0 + a.qd.length()));
        if let (Some(x), Some(y)) = (&a.slide, &b.slide) {
            assert!((x.rate - y.rate).length() <= 1e-12 * (1.0 + x.rate.length()), "a slide's rate");
        }
    }
}

#[test]
fn a_response_over_a_span_matches_the_whole_trees_at_its_links() {
    for tree in [branched(), bushed()] {
        a_response_over_a_span_matches_the_whole_trees_at_its_links_on(tree);
    }
}

fn a_response_over_a_span_matches_the_whole_trees_at_its_links_on(tree: Tree) {
    let mut whole = tree;
    let mut part = whole.clone();
    let src =
        [Source::Link(3, Sv::new(DVec3::new(0.0, 1.0, 0.0), DVec3::new(0.0, 0.0, 2.0))), Source::Joint(5, DVec3::X)];
    whole.propagate(&src);
    let mut span = Vec::new();
    part.span([3, 5, 7], &mut span);
    assert_eq!(span, vec![0, 1, 2, 3, 4, 5, 7]);
    part.respond(&span, &src);
    for &k in &span {
        assert!(close(part.links[k].dyn_.dv, whole.links[k].dyn_.dv), "link {k}");
    }
}

/// Each link's `Ω` (`omega.rs`) answers an impulse at that link as the path response does: for every link of a
/// branched tree (hinges, a slider, balls, a weld, a free root) and impulses in every direction, the link's velocity
/// change from `Ω f` matches the response along its path to 1e-12 of its size.
#[test]
fn omega_answers_an_impulse_at_its_link_as_the_response_does() {
    for tree in [branched(), bushed()] {
        omega_answers_an_impulse_at_its_link_as_the_response_does_on(tree);
    }
}

fn omega_answers_an_impulse_at_its_link_as_the_response_does_on(mut t: Tree) {
    t.compute_omega();
    let impulses = [
        Sv::new(DVec3::new(0.3, -0.1, 0.2), DVec3::new(1.0, 2.0, -0.5)),
        Sv::new(DVec3::ZERO, DVec3::new(0.0, -3.0, 0.0)),
        Sv::new(DVec3::new(0.0, 0.0, 1.0), DVec3::ZERO),
    ];
    for k in 0..t.links.len() {
        for &f in &impulses {
            let mut span = Vec::new();
            t.span([k], &mut span);
            t.respond(&span, &[Source::Link(k, f)]);
            let want = t.links[k].dyn_.dv;
            let got = t.omega_mul(k, f);
            let size = want.ang.length() + want.lin.length();
            let err = (got.ang - want.ang).length() + (got.lin - want.lin).length();
            assert!(err <= 1e-12 * size.max(1.0), "link {k}: {got:?} against {want:?}");
        }
    }
}

#[test]
fn merged_paths_preserve_pending_bits() {
    let mut actual = branched();
    let mut reference = actual.clone();
    let bits = |v: DVec3| v.to_array().map(f64::to_bits);
    let mut inputs = sources();
    inputs.push(Source::Link(0, Sv::new(DVec3::X, DVec3::Y)));
    for a in &inputs {
        for b in &inputs {
            for src in [&[*a][..], &[*a, *b][..]] {
                actual.push_impulse(src);
                let mut path = Vec::new();
                reference.span(src.iter().map(super::source_link), &mut path);
                reference.inward(&path, src);
                for i in path {
                    if let Some(l) = reference.links.get_mut(i) {
                        l.dyn_.pending_u += l.dyn_.su;
                        if l.parent == Parent::Free {
                            reference.pending_root += l.dyn_.sp;
                        }
                    }
                }
                assert_eq!(bits(actual.pending_root.lin), bits(reference.pending_root.lin));
                assert_eq!(bits(actual.pending_root.ang), bits(reference.pending_root.ang));
                for (x, y) in actual.links.iter().zip(&reference.links) {
                    assert_eq!(bits(x.dyn_.pending_u), bits(y.dyn_.pending_u));
                }
            }
        }
    }
}

/// A link on a sprung hinge to the world, turned about its own centre: a unit torque impulse about the hinge turns it
/// at `1 / (I + A)`, the spring's armature `A = ¼ h² k` (`dynamics.rs`, `compliance`) holding `A / (I + A)` of the
/// response's `Δq̇ᵀ M Δq̇` and the body its own `I / (I + A)` (`kn-constraint` reads the body's share for a contact's
/// stiffness, decisions §151).
#[test]
fn a_sprung_hinges_armature_holds_its_share_of_a_response() {
    use kn_units::NewtonMetersPerRadian;
    let (k, h, inertia) = (2.0e4, 1.0 / 240.0, 0.3);
    let compliance = crate::Compliance { angular_stiffness: NewtonMetersPerRadian::new(k), ..Default::default() };
    let desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z)
        .with_compliance(compliance);
    let link = Link {
        body: 0,
        parent: Parent::World(0),
        joint: Some((0, desc)),
        q: JointPos::Angle(0.0),
        qd: DVec3::ZERO,
        pose: Pose::IDENTITY,
        mass: 2.0,
        inertia: DVec3::new(0.1, 0.2, inertia),
        added: kn_body::Si::ZERO,
        damping: kn_body::Si::ZERO,
        force: DVec3::ZERO,
        torque: DVec3::ZERO,
        v: Sv::ZERO,
        dyn_: LinkDynamics::default(),
        rk: Stage::default(),
        riders: Vec::new(),
        slide: None,
    };
    let statics = [Pose::IDENTITY];
    let mut t = Tree { links: vec![link], ..Tree::default() };
    t.forward_kinematics(&statics);
    assert!(t.articulated_body(&statics, DVec3::ZERO, h));
    let mut span = Vec::new();
    t.span([0], &mut span);
    assert!(t.springs_on(&span));
    let j = Sv::new(DVec3::Z, DVec3::ZERO);
    t.respond(&span, &[Source::Link(0, j)]);
    let response = t.links[0].dyn_.dv.dot(j);
    let armature = 0.25 * h * h * k;
    assert!((response * (inertia + armature) - 1.0).abs() < 1e-12, "response {response}");
    let held = t.spring_energy(&span, h) / response;
    assert!((held - armature / (inertia + armature)).abs() < 1e-12, "the armature's share {held}");
}
