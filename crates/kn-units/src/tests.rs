use super::*;

#[test]
fn min_and_max_are_deterministic_for_signed_zero_and_nan() {
    // IEEE 754 leaves min(-0, +0) to the platform; ours always orders -0 below +0, and NaN wins.
    assert!(Meters::new(-0.0).min(Meters::new(0.0)).value().is_sign_negative());
    assert!(Meters::new(0.0).max(Meters::new(-0.0)).value().is_sign_positive());
    assert!(Meters::new(f64::NAN).max(Meters::new(1.0)).is_nan());
    assert_eq!(Meters::new(5.0).clamp(Meters::new(1.0), Meters::new(0.5)), Meters::new(0.5));
}
