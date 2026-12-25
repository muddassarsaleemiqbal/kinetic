//! RL-01's Hertz half (`rail.md` §8): the elliptic integrals and the ellipse against their closed forms.

use core::f64::consts::PI;

use kn_units::{Newtons, Pascals};

use super::elliptic::by_ratio;
use super::*;

#[test]
fn the_elliptic_integrals_match_their_known_values() {
    // K and E at modulus 1/√2: Γ(1/4)² / (4√π) and its companion (Abramowitz & Stegun table 17.1).
    let (k, e) = complete(libm::sqrt(0.5));
    assert!((k - 1.854_074_677_301_372).abs() < 1e-15, "{k}");
    assert!((e - 1.350_643_881_047_675_5).abs() < 1e-15, "{e}");
    let (k0, e0) = complete(0.0);
    assert!((k0 - PI / 2.0).abs() < 1e-15 && (e0 - PI / 2.0).abs() < 1e-15);
    // The series and the difference agree where both hold.
    let (k, e) = complete(0.02);
    assert!(((k - e) / 4e-4 - difference(0.02)).abs() < 1e-11);
    // By the axis ratio both are the same, to a circle.
    for e in [0.0, 1e-5, 0.01, 0.3, 0.8, 0.999] {
        let g = libm::sqrt(1.0 - e * e);
        let (k, beyond) = by_ratio(g);
        assert!((k / complete(e).0 - 1.0).abs() < 1e-13, "{e}");
        assert!((k * (0.5 + (1.0 - g * g) * beyond) / difference(e) - 1.0).abs() < 1e-11, "{e}");
    }
}

/// Steel on steel: E 210 GPa, ν 0.28 (`rail.md` §1.2): E* = E / (2 (1 − ν²)).
fn steel() -> Pascals {
    contact_modulus((Pascals::new(210e9), 0.28), (Pascals::new(210e9), 0.28))
}

#[test]
fn a_circle_follows_hertz_and_an_ellipse_its_own_equations() {
    assert!((steel().value() - 210e9 / (2.0 * (1.0 - 0.28 * 0.28))).abs() < 1.0);
    // A ball of 0.46 m on a flat: a³ = 3 N R / (4 E*), δ = a² / R.
    let n = 100_000.0;
    let ball = patch(Newtons::new(n), (1.0 / 0.46, 1.0 / 0.46), steel()).unwrap();
    let a = libm::cbrt(3.0 * n * 0.46 / (4.0 * steel().value()));
    assert!((ball.along.value() / a - 1.0).abs() < 1e-12 && (ball.across.value() / a - 1.0).abs() < 1e-6);
    assert!((ball.approach.value() / (a * a / 0.46) - 1.0).abs() < 1e-6);
    // RL-01: a 0.46 m wheel on a 300 mm rail crown under 100 kN. The axes satisfy both of Johnson's equations, and land
    // in the design's 6–8 mm by 4–6 mm.
    let p = patch(Newtons::new(n), (1.0 / 0.46, 1.0 / 0.3), steel()).unwrap();
    let (a, b) = (p.along.value(), p.across.value());
    let e = libm::sqrt(1.0 - b * b / (a * a));
    let (k, ee) = complete(e);
    let small = 3.0 * n * difference(e) / (2.0 * PI * steel().value() * a * a * a);
    let large = small * ((a * a / (b * b)) * ee - k) / (k - ee);
    assert!((small / (0.5 / 0.46) - 1.0).abs() < 1e-4, "{small}");
    assert!((large / (0.5 / 0.3) - 1.0).abs() < 1e-4, "{large}");
    assert!((0.006..0.008).contains(&a) && (0.004..0.006).contains(&b), "{a} {b}");
    // Swapping the directions swaps the axes.
    let q = patch(Newtons::new(n), (1.0 / 0.3, 1.0 / 0.46), steel()).unwrap();
    assert!((q.along - p.across).value().abs() < 1e-15 && (q.across - p.along).value().abs() < 1e-15);
    assert!(patch(Newtons::new(0.0), (1.0, 1.0), steel()).is_none());
}

/// Working the ellipse's proportions out once and loading it afterwards gives the patch the one-shot call gives,
/// to the last bit: the rail rows ask for two loads on one pair of curvatures.
#[test]
fn a_shape_loaded_afterwards_is_the_patch_the_one_shot_call_gives() {
    let modulus = contact_modulus((Pascals::new(2.1e11), 0.3), (Pascals::new(2.1e11), 0.3));
    let mut seen = 0u32;
    for &kx in &[0.0025, 0.004, 0.02, 0.1, 1.0, 3.3, 20.0, 1000.0] {
        for &ky in &[0.0025, 0.004, 0.02, 0.1, 1.0, 3.3, 20.0, 1000.0] {
            let form = shape((kx, ky)).expect("positive curvatures have a shape");
            for &load in &[1.0, 17.5, 1e3, 8.5e4, 1.2e6] {
                let one = patch(Newtons::new(load), (kx, ky), modulus);
                let split = patch_of(&form, Newtons::new(load), modulus);
                assert_eq!(one, split, "{kx} {ky} {load}");
                seen += 1;
            }
        }
    }
    assert_eq!(seen, 320);
    assert_eq!(shape((0.0, 1.0)), None);
    assert_eq!(shape((1.0, f64::NAN)), None);
    let form = shape((1.0, 2.0)).expect("positive curvatures have a shape");
    assert_eq!(patch_of(&form, Newtons::new(0.0), modulus), None);
    assert_eq!(patch_of(&form, Newtons::new(1.0), Pascals::new(0.0)), None);
}

/// The series the difference falls back to below `e² = 1e-4` is the integrals' own, so it must meet the means at that
/// switch: `(K − E)/e² = (π/4)(1 + 3e²/8 + 15e⁴/64 + …)`. Before 2026-12-25 its third term read `45e⁴/256`, which is
/// a thousand times further out at the switch than the series can be.
#[test]
fn the_small_modulus_series_meets_the_means_where_it_takes_over() {
    // Only down to 5e-5: below that the means themselves lose the digits, which is why the series is there at all.
    for e2 in [1e-4, 9e-5, 5e-5] {
        let e = libm::sqrt(e2);
        let (k, ee) = super::elliptic::complete(e);
        let (series, means) = (super::elliptic::difference(e), (k - ee) / e2);
        assert!((series - means).abs() < 1e-11, "at e² {e2}: series {series}, means {means}");
    }
}
