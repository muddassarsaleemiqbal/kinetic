use super::{depth, induced};

#[test]
fn aero_07_the_vortex_ring_curve() {
    // Momentum by hand: hover 1; climb at v_h, (√5 − 1)/2; windmill brake at −3 v_h, (3 − √5)/2.
    assert!((induced(0.0) - 1.0).abs() < 1e-12);
    assert!((induced(1.0) - (5.0_f64.sqrt() - 1.0) / 2.0).abs() < 1e-12);
    assert!((induced(-3.0) - (3.0 - 5.0_f64.sqrt()) / 2.0).abs() < 1e-12);
    // Leishman's quartic at −1 is 1.816; §7.1 asks 5 %. The induced velocity peaks, at about twice hover's, inside
    // the ring state's core.
    assert!((induced(-1.0) / 1.816 - 1.0).abs() < 0.05, "{}", induced(-1.0));
    assert!(induced(-1.4) > induced(-1.0) && induced(-1.4) > induced(-1.7) && induced(-1.4) > 2.0);
    // Continuous where the quartic meets momentum, at both ends.
    assert!((induced(-2.0 + 1e-12) - induced(-2.0)).abs() < 1e-9);
    assert!((induced(-1e-12) - induced(0.0)).abs() < 1e-9);
    // Ideal autorotation, x + v_i/v_h = 0, near −1.77 v_h.
    let x = -1.7715;
    assert!((x + induced(x)).abs() < 1e-3, "{}", x + induced(x));
    // Rough in the ring state hovering straight down; clean once moving forward at v_h.
    assert!((depth(-1.0, 0.0) - 1.0).abs() < 1e-12);
    assert!(depth(-1.0, 1.0) == 0.0 && depth(-2.0, 0.0) == 0.0 && depth(0.0, 0.0) == 0.0);
}
