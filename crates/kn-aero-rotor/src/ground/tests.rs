use super::{induced_ratio, thrust_ratio};

#[test]
fn aero_05_rotor_ground_effect() {
    // §7.1 by hand: T_IGE / T_OGE = 1 / (1 − (1/4)²) = 1.0667 at z/R = 1 and 1 / (1 − (1/2)²) = 1.3333 at 0.5.
    assert!((thrust_ratio(1.0, 0.0) - 16.0 / 15.0).abs() < 1e-12);
    assert!((thrust_ratio(0.5, 0.0) - 4.0 / 3.0).abs() < 1e-12);
    // Forward flight takes it away: at twice the induced velocity a fifth is left.
    assert!((1.0 - induced_ratio(0.5, 2.0) - 0.25 / 5.0).abs() < 1e-12);
    // Finite and continuous below the model's range, down to the ground itself.
    for height in [0.49, 0.25, 0.1, 0.0] {
        assert!((thrust_ratio(height, 0.0) - 4.0 / 3.0).abs() < 1e-12, "{height}");
    }
}
