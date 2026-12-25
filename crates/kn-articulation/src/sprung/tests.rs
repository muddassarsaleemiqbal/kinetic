//! A sprung tree's answer to an impulse is the plain tree's to that impulse and to what the springs push back with.

use kn_body::Sv;
use kn_math::{DMat3, DVec3};

use crate::sparse::tests::branched;
use crate::{Source, Tree};

fn apart(a: Sv, b: Sv) -> f64 {
    let d = a - b;
    (d.lin.length() + d.ang.length()) / (1e-3 + a.lin.length() + a.ang.length())
}

#[test]
fn springs_on_the_joints_push_back_within_the_answer() {
    // As a free motion leaves it laid out flat, and as another pass does.
    let (mut moved, mut stands) = (branched(), branched());
    assert!(moved.integrate_free(&[], DVec3::NEG_Y * 9.81, 1.0 / 240.0));
    stands.links.iter_mut().for_each(|l| l.rk.rot_free = l.pose.rotation);
    push_back(moved);
    push_back(stands);
}

fn push_back(mut plain: Tree) {
    plain.compute_omega();
    let n = plain.links.len();
    assert!(plain.takes_springs());
    let kept = plain.answers_kept();

    // With no springs it answers as it did.
    let mut same = plain.clone();
    assert!(same.answer_sprung(&vec![DMat3::ZERO; n]));
    same.compute_omega();
    let f = Sv::new(DVec3::new(0.1, -0.4, 0.3), DVec3::new(2.0, -1.0, 0.5));
    for i in 0..n {
        assert!(apart(plain.omega_mul(i, f), same.omega_mul(i, f)) < 1e-11, "link {i}");
    }

    // With them, some stiff and some soft: a ball's by axes of its own.
    let springs: Vec<DMat3> = (0..n)
        .map(|i| {
            let k = [0.0, 3.0, 400.0, 0.02][i % 4];
            let j = DVec3::new(0.6, 0.0, 0.8);
            let along = DMat3::from_cols(j * j.x, j * j.y, j * j.z);
            if plain.links[i].dyn_.n == 3 {
                along * k + DMat3::from_diagonal(DVec3::new(1.0, 2.0, 0.5))
            } else {
                DMat3::from_diagonal(DVec3::X * k)
            }
        })
        .collect();
    assert!(plain.links.iter().any(|l| l.dyn_.n == 3) && plain.links.iter().any(|l| l.dyn_.n == 1));
    let mut sprung = plain.clone();
    assert!(sprung.answer_sprung(&springs));
    let sources = [Source::Link(6, f), Source::Joint(5, DVec3::new(0.7, 0.0, 0.0)), Source::Link(3, f)];
    let all: Vec<usize> = (0..n).collect();
    sprung.respond(&all, &sources);
    let mut with_springs = sources.to_vec();
    with_springs.extend((0..n).map(|i| Source::Joint(i, -(springs[i] * sprung.links[i].dyn_.dqd))));
    plain.respond(&all, &with_springs);
    for i in 0..n {
        let off = apart(sprung.links[i].dyn_.dv, plain.links[i].dyn_.dv);
        assert!(off < 1e-10, "link {i}: {off:e} apart");
    }

    sprung.compute_omega();
    // A joint's own answer is what `respond` finds for it.
    for i in 1..n {
        for (k, e) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate().take(sprung.links[i].dyn_.n) {
            sprung.respond(&all, &[Source::Joint(i, e)]);
            let (found, own) = (sprung.links[i].dyn_.dqd, sprung.joint_answer(i).col(k));
            assert!((found - own).length() < 1e-10 * (1e-3 + found.length()), "joint {i}: {found} against {own}");
        }
    }

    // And put back, it answers to the bit as it did.
    sprung.answer_as(&kept, true);
    assert!((0..n).all(|i| sprung.links[i].dyn_.dinv == plain.links[i].dyn_.dinv));
    assert!((0..n).all(|i| sprung.omega_mul(i, f) == plain.omega_mul(i, f)));
}
