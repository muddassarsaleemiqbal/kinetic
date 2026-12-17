use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

use super::hegedus::{bulldozing, passive_coefficients};

#[test]
fn bulldozing_by_hand() {
    // φ = 0: N_c = π + 2, N_q = 1, N_γ / tan φ → 4, so K_pc = π + 2 and K_pγ = 9.
    let (kpc, kpg) = passive_coefficients(Radians::new(0.0));
    assert!((kpc - (core::f64::consts::PI + 2.0)).abs() < 1e-12 && (kpg - 9.0).abs() < 1e-12);
    let r = bulldozing(
        Meters::new(0.5),
        Meters::new(0.1),
        Pascals::new(20_000.0),
        Radians::new(0.0),
        PascalsPerMeter::new(16_000.0),
    );
    let hand = 0.5 * (20_000.0 * 0.1 * (core::f64::consts::PI + 2.0) + 0.5 * 16_000.0 * 0.01 * 9.0);
    assert!((r.value() - hand).abs() < 1e-9 * hand);
    // φ = 30°: N_q = e^(π/√3) · 3 = 18.401, N_c = 30.140, N_γ = 22.402 (Vesić); cos² φ = 0.75.
    let (kpc, kpg) = passive_coefficients(Radians::new(30f64.to_radians()));
    let t = 30f64.to_radians().tan();
    let nq = (core::f64::consts::PI * t).exp() * 3.0;
    let (nc, ng) = ((nq - 1.0) / t, 2.0 * (nq + 1.0) * t);
    assert!((kpc - (nc - t) * 0.75).abs() < 1e-12 && (kpg - (2.0 * ng / t + 1.0) * 0.75).abs() < 1e-12);
    assert!((nq - 18.401).abs() < 1e-3 && (nc - 30.140).abs() < 1e-3 && (ng - 22.402).abs() < 1e-3);
    // Nothing ahead, nothing to push.
    assert_eq!(
        bulldozing(Meters::new(0.5), Meters::new(0.0), Pascals::new(1.0), Radians::new(0.3), PascalsPerMeter::new(1.0))
            .value(),
        0.0
    );
}
