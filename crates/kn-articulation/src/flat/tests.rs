//! A tree stepped laid out flat goes as the tree itself does, and is left with the same answers.

use kn_body::{Si, Sv};
use kn_math::{DMat3, DVec3};

use super::Flat;
use crate::rk4::Smooth;
use crate::sparse::tests::branched;
use crate::{Held, Source, Tree};

const H: f64 = 1.0 / 240.0;
const G: DVec3 = DVec3::new(0.0, -9.81, 0.0);

fn off(a: Sv, b: Sv) -> f64 {
    (a - b).ang.length() + (a - b).lin.length()
}

fn apart(a: DMat3, b: DMat3) -> f64 {
    (a - b).to_cols_array().iter().fold(0.0, |m, x| m.max(x.abs()))
}

fn between(a: &Si, b: &Si) -> f64 {
    apart(a.aa, b.aa).max(apart(a.al, b.al)).max(apart(a.ll, b.ll))
}

/// A tree of every kind of joint, turning, with springs, dampers, a drive and forces held on it.
fn busy() -> Tree {
    use kn_units::{NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter};
    let mut t = branched();
    let mut turn =
        [DVec3::new(1.9, -2.4, 0.7), DVec3::new(-3.3, 1.8, 0.5), DVec3::new(0.6, 2.1, -1.9)].into_iter().cycle();
    for (i, l) in t.links.iter_mut().enumerate() {
        let qd = turn.next().unwrap();
        l.qd = if l.q.turns_freely() { qd } else { DVec3::new(qd.x, 0.0, 0.0) };
        l.force = qd * 3.0;
        l.torque = qd.cross(G) * 0.1;
        if let Some((_, desc)) = &mut l.joint {
            desc.compliance.angular_damping = NewtonMeterSecondsPerRadian::new(0.05);
            desc.compliance.linear_damping = NewtonSecondsPerMeter::new(0.4);
            if i % 2 == 0 {
                desc.compliance.angular_stiffness = NewtonMetersPerRadian::new(7.0);
                desc.compliance.linear_stiffness = NewtonsPerMeter::new(300.0);
            }
        }
    }
    (t.root_w, t.root_v) = (DVec3::new(0.4, -1.1, 2.0), DVec3::new(1.0, 0.3, -0.6));
    let drive = &mut t.links[1].dyn_;
    (drive.drive, drive.drive_damping, drive.geometric) = (3.0, 0.7, 0.02);
    let on = |link: usize, force: DVec3| Held {
        link,
        force,
        moment: force.cross(G) * 0.01,
        local: DVec3::new(0.02, -0.1, 0.05),
        tau: DVec3::new(0.3, 0.0, 0.0),
        joint: None,
        stop: false,
        row: None,
    };
    t.held = vec![on(2, DVec3::X * 4.0), on(2, DVec3::Z), on(5, DVec3::Y * -9.0)];
    t
}

/// Their inertias too if `whole`: at a free motion's end nothing reads them.
fn assert_same(flat: &Tree, old: &Tree, when: &str, whole: bool) {
    assert_eq!(flat.held, old.held);
    assert!(off(flat.root_sv, old.root_sv) < 1e-11, "{:?} against {:?}", flat.root_sv, old.root_sv);
    assert!(between(&flat.root_ia_inv, &old.root_ia_inv) < 1e-11);
    for (i, (a, b)) in flat.links.iter().zip(&old.links).enumerate() {
        let at = format!("{when}, link {i}");
        assert!((a.qd - b.qd).length() < 1e-11, "{at}: {} against {}", a.qd, b.qd);
        assert!((a.pose.position - b.pose.position).length() < 1e-12, "{at}");
        assert!(a.pose.rotation.dot(b.pose.rotation).abs() > 1.0 - 1e-14, "{at}");
        assert!(off(a.v, b.v) < 1e-10, "{at}: {:?} against {:?}", a.v, b.v);
        let (a, b) = (&a.dyn_, &b.dyn_);
        assert_eq!((a.n, a.at.distance(b.at) < 1e-12), (b.n, true), "{at}");
        assert!(!whole || between(&a.ia, &b.ia) < 1e-11, "{at}: {:?} against {:?}", a.ia, b.ia);
        assert!(apart(a.dinv, b.dinv) < 1e-9 * (1.0 + b.dinv.x_axis.x), "{at}: {} against {}", a.dinv, b.dinv);
        assert!((a.armature - b.armature).abs() < 1e-15, "{at}");
        assert!(a.s.iter().zip(&b.s).chain(a.u.iter().zip(&b.u)).all(|(a, b)| off(*a, *b) < 1e-11), "{at}");
    }
}

#[test]
fn a_tree_laid_out_flat_goes_as_it_did() {
    for smooth in [Smooth::Free, Smooth::Held] {
        let (mut flat, mut old) = (busy(), busy());
        flat.forward_kinematics(&[]);
        old.forward_kinematics(&[]);
        for step in 0..40 {
            assert!(flat.integrate_free_with(&[], G, H, (true, smooth)));
            assert!(old.integrate_free_with(&[], G, H, (false, smooth)));
            assert_same(&flat, &old, &format!("step {step}, {smooth:?}"), false);
            flat.compute_omega();
            old.compute_omega();
            for (i, (a, b)) in flat.links.iter().zip(&old.links).enumerate() {
                let apart = a.dyn_.omega.iter().zip(&b.dyn_.omega).map(|(a, b)| off(*a, *b)).fold(0.0, f64::max);
                assert!(apart < 1e-9, "step {step}, link {i}: {apart:e}");
            }
            // A blow, and the move on from there.
            for t in [&mut flat, &mut old] {
                t.push_impulse(&[Source::Link(4, Sv::new(G * 0.02, DVec3::X * 0.5)), Source::Joint(1, DVec3::X * 0.3)]);
                t.flush();
                t.refresh_velocities();
                (t.root_w, t.root_v) = (t.root_sv.ang, t.root_sv.lin);
                t.integrate_positions(&[], H);
            }
            let (enough, whole) = (if smooth == Smooth::Held { 1e-9 } else { 0.0 }, smooth == Smooth::Free);
            let kept = flat.momenta_kept(G, H);
            let laid = Flat::again(&mut flat, &[], G, H).unwrap();
            flat.settle_flat(laid, (&kept.0, &kept.1), enough, whole);
            let kept = old.momenta_kept(G, H);
            assert!(old.articulated_body_with(&[], G, (0.0, H), Some(0.0)));
            old.move_to(&kept.0, &kept.1, enough);
            assert_same(&flat, &old, &format!("step {step}'s move, {smooth:?}"), true);
            for (a, b) in flat.links.iter().zip(&old.links) {
                assert!((a.dyn_.qdd - b.dyn_.qdd).length() < 1e-9 || !whole, "{} against {}", a.dyn_.qdd, b.dyn_.qdd);
            }
            // What blows would set going, read off it as it stands, and found on the other.
            let blows =
                [4, 2].map(|link: usize| (link, old.links[link].pose.position + G * 0.02, DVec3::new(0.5, 0.2, -0.3)));
            let shoved = flat.flat.0.as_deref().unwrap().shoved(blows.into_iter()).unwrap();
            old.propagate(
                &blows.map(|(link, at, by)| Source::Link(link, Sv::force_at(by, at - old.links[link].pose.position))),
            );
            for ((at, dv), l) in shoved.iter().zip(&old.links) {
                assert!(at.distance(l.dyn_.at) < 1e-12 && off(*dv, l.dyn_.dv) < 1e-9, "{dv:?} against {:?}", l.dyn_.dv);
            }
            flat.transmitted_forces(H);
            old.transmitted_forces(H);
            for (a, b) in flat.links.iter().zip(&old.links) {
                assert!(off(a.dyn_.dv, b.dyn_.dv) < 1e-9 && off(a.dyn_.a, b.dyn_.a) < 1e-9);
            }
        }
        let moved = old.links.iter().zip(&busy().links).map(|(a, b)| (a.qd - b.qd).length()).fold(0.0, f64::max);
        assert!(moved > 1.0, "nothing happened: {moved}");
    }
}
