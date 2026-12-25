//! A pair just past the start of its slide, against the hand solution of Coulomb's law for it.

use super::within_ellipses;
use crate::block::Terms;
use crate::block::ball::Balls;

/// Two rows of unit stiffness, the first asked 5 % past the unit circle and the second for a thousandth of it. Sliding,
/// the force `λ` stands on the circle against its slip `w = r + λ`: `w = −ς λ` with `λ_x ≈ 1` gives `ς = 0.05`, and so
/// `λ_y = −r_y / (1 + ς)`. Turned straight against the slip, a small `λ_y` comes back twenty times as large the other
/// way, and never settled. With the circle a third further along, as where the free motion held a part of the force, the
/// same slide leaves that much more.
#[test]
fn a_pair_just_past_its_slides_start_pushes_against_its_slip() {
    for held in [0.0, 1.0 / 3.0] {
        let r = [-1.05 - held, 1e-3];
        let terms = [(r[0], held), (r[1], 0.0)].map(|(r, c)| Terms { r, lo: c - 1.0, hi: c + 1.0, soft: 0.0 });
        let solve = |t: &[Terms]| (t.iter().map(|t| (-t.r).clamp(t.lo, t.hi)).collect::<Vec<f64>>(), true);
        let residual = |x: &[f64]| r.iter().zip(x).map(|(r, x)| r + x).collect::<Vec<f64>>();
        let x =
            within_ellipses(&terms, &[(0, 1)], solve, (residual, &[1.0, 1.0]), |_, _, _| None, &mut Balls::default());
        println!("{x:?}");
        assert!((x[0] - held - 1.0).abs() < 1e-6 && (x[1] + 1e-3 / 1.05).abs() < 1e-8, "{x:?}");
    }
}
