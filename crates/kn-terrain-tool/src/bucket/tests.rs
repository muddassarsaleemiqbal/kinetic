use kn_units::{CubicMeters, Meters};

use super::capacity::{heap_volume, heaped_volume};

#[test]
fn a_heap_is_a_hip_roof_of_one_to_one_slopes() {
    // Over a square opening the roof is a pyramid of height s/2: s³/6.
    assert!((heap_volume(Meters::new(1.2), Meters::new(1.2)).value() - 1.2f64.powi(3) / 6.0).abs() < 1e-15);
    // Over 1 m by 2 m: the prism (1 × 0.5 / 2) × 1 m between the ends, plus the two half-pyramids (1 × 0.5 × 0.5 /
    // 3 each) = 0.25 + 1/6 = 5/12, whichever side is named first.
    for (w, l) in [(1.0, 2.0), (2.0, 1.0)] {
        assert!((heap_volume(Meters::new(w), Meters::new(l)).value() - 5.0 / 12.0).abs() < 1e-15);
    }
    let v = heaped_volume(CubicMeters::new(1.0), Meters::new(1.0), Meters::new(2.0));
    assert!((v.value() - 17.0 / 12.0).abs() < 1e-15);
}
