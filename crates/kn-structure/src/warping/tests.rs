//! STR-08: an IPE 200 and an SHS 100 × 5 cantilever, 2 m long, twisted by 1 kN·m at the tip.

use kn_units::{Meters, MetersToSixth, NewtonMeters, Pascals, SquareMeters};

use super::Twisted;
use crate::Profile;

/// Steel: E 210 GPa, G = E / 2(1 + 0.3).
const STEEL: (f64, f64) = (210e9, 210e9 / 2.6);

/// Millimetres.
fn mm(x: f64) -> Meters {
    Meters::new(x * 1e-3)
}

/// The twist at the tip and the warping curvature at the root by finite differences on `n` intervals: with
/// `ψ = φ'`, `E I_w ψ'' − G I_t ψ = −T`, `ψ(0) = 0` and `ψ'(L) = 0`, solved by the tridiagonal (Thomas) algorithm,
/// and `φ(L)` its trapezoidal integral; an independent check of the closed form.
fn by_differences(t: &Twisted, torque: f64, n: usize) -> (f64, f64) {
    let (ew, gj) = (t.modulus.value() * t.warping.value(), t.shear_modulus.value() * t.torsion.value());
    let h = t.length.value() / f64::from(u32::try_from(n).unwrap_or(1));
    // Unknowns ψ_1..ψ_n; ψ_0 = 0; the free end's ψ'(L) = 0 by a mirrored node.
    let (diag, off) = (-2.0 * ew / (h * h) - gj, ew / (h * h));
    let mut sub = vec![off; n];
    let mut main = vec![diag; n];
    let sup = vec![off; n];
    let mut rhs = vec![-torque; n];
    if let Some(last) = sub.last_mut() {
        *last = 2.0 * off;
    }
    for i in 1..n {
        let w = sub[i] / main[i - 1];
        main[i] -= w * sup[i - 1];
        rhs[i] -= w * rhs[i - 1];
    }
    let mut psi = vec![0.0; n];
    psi[n - 1] = rhs[n - 1] / main[n - 1];
    for i in (0..n - 1).rev() {
        psi[i] = (rhs[i] - sup[i] * psi[i + 1]) / main[i];
    }
    let mut twist = 0.5 * psi[n - 1] * h;
    for p in psi.iter().take(n - 1) {
        twist += p * h;
    }
    (twist, psi[0] / h)
}

/// The IPE 200 from its own profile, warping restrained at the root.
fn ipe() -> Twisted {
    let q =
        Profile::I { depth: mm(200.0), width: mm(100.0), web: mm(5.6), flange: mm(8.5), root: mm(12.0) }.properties();
    Twisted {
        length: Meters::new(2.0),
        torsion: q.torsion,
        warping: q.warping,
        sectorial: SquareMeters::new((0.2 - 0.0085) * 0.1 / 4.0),
        modulus: Pascals::new(STEEL.0),
        shear_modulus: Pascals::new(STEEL.1),
    }
}

/// STR-08: the IPE 200 twists as the differences say, within 2 % (tip twist and root warping stress), develops a
/// warping stress at its flange tips, and twists more than 20 times as much as the closed SHS 100 × 5, which is
/// lighter (14.9 against 22.4 kg/m).
#[test]
fn str_08_an_open_section_warps_and_twists_far_more_than_a_closed_one() {
    let torque = NewtonMeters::new(1e3);
    let open = ipe();
    let (twist, curvature) = by_differences(&open, 1e3, 20_000);
    let got = open.twist(torque).value();
    assert!((got / twist - 1.0).abs() < 0.02, "twist {got} against {twist}");
    let stress = open.warping_stress(torque).value();
    let expected = open.modulus.value() * open.sectorial.value() * curvature;
    assert!(stress > 0.0 && (stress / expected - 1.0).abs() < 0.02, "σ_w {stress} against {expected}");
    let q = Profile::Box { height: mm(100.0), width: mm(100.0), wall: mm(5.0), corner: mm(0.0) }.properties();
    let closed =
        Twisted { torsion: q.torsion, warping: MetersToSixth::new(0.0), sectorial: SquareMeters::new(0.0), ..open };
    let ratio = got / closed.twist(torque).value();
    assert!(ratio > 20.0, "the open section twists {ratio} times as much");
}
