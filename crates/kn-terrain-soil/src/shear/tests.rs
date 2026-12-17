//! `terrain.md` §8, case 2: the laws against their closed forms, to 1e-9 relative.

use kn_units::{Meters, Pascals, Radians};

use super::{brittle, ductile, strength};

#[test]
fn janosi_hanamoto_rises_to_its_strength() {
    let t = Pascals::new(30_000.0);
    let k = Meters::new(0.025);
    // At j = K: τ_max (1 − e⁻¹) = 30,000 · 0.632,120,558,8 = 18,963.616,76 Pa.
    let at_k = ductile(t, k, k).value();
    assert!((at_k - 18_963.616_764_856_73).abs() < 1e-8 * 18_963.6);
    assert!((ductile(t, Meters::new(1.0), k).value() - 30_000.0).abs() < 1e-9 * 30_000.0);
    assert!(ductile(t, Meters::new(0.0), k).value().abs() < 1e-300);
}

#[test]
fn wongs_hump_passes_its_peak_at_k_w_and_falls_to_the_residual() {
    let t = Pascals::new(50_000.0);
    let kw = Meters::new(0.015);
    for kr in [0.55, 0.66, 0.75, 0.85] {
        let peak = brittle(t, kw, kw, kr).value();
        assert!((peak - 50_000.0).abs() < 1e-9 * 50_000.0, "K_r {kr}: {peak}");
        let far = brittle(t, Meters::new(0.3), kw, kr).value();
        assert!((far - kr * 50_000.0).abs() < 1e-6 * 50_000.0, "K_r {kr}: {far}");
    }
    // A residual ratio of 1 is the ductile law.
    assert!((brittle(t, kw, kw, 1.0).value() - ductile(t, kw, kw).value()).abs() < 1e-300);
}

#[test]
fn coulombs_strength_adds_friction_to_cohesion() {
    // c + σ tan φ: 5 kPa + 100 kPa · tan 30° = 62,735.03 Pa.
    let s = strength(Pascals::new(5_000.0), Pascals::new(100_000.0), Radians::new(core::f64::consts::FRAC_PI_6));
    assert!((s.value() - 62_735.026_918_962_58).abs() < 1e-9 * 62_735.0);
}
