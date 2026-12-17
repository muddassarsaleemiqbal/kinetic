use kn_terrain_soil::SoilKind;
use kn_units::{Meters, Pascals, Radians};

use super::lyasko::{SLIP_CAP, grouser_side_shear, slip_sinkage, slip_sinkage_k};

#[test]
fn slip_sinkage_by_hand() {
    let z0 = Meters::new(0.05);
    let k = slip_sinkage_k(SoilKind::Loam).unwrap();
    let deep = Meters::new(1.0);
    assert_eq!(slip_sinkage(z0, 0.0, k, deep).value(), 0.0);
    // i = 0.5: k z0 · 0.5 / 0.5 = k z0.
    assert!((slip_sinkage(z0, 0.5, k, deep).value() - k * 0.05).abs() < 1e-15);
    // Spinning in place: the divisor stops at 1 − 0.92.
    let spin = slip_sinkage(z0, 1.0, k, deep).value();
    assert!((spin - k * 0.05 / (1.0 - SLIP_CAP)).abs() < 1e-12);
    // Reversing slips the same; the bedrock caps it.
    assert_eq!(slip_sinkage(z0, -0.5, k, deep), slip_sinkage(z0, 0.5, k, deep));
    assert_eq!(slip_sinkage(z0, 1.0, k, Meters::new(0.1)).value(), 0.1);
    assert!(slip_sinkage_k(SoilKind::Gravel).is_none());
}

#[test]
fn grouser_side_shear_by_hand() {
    // 5 cm grousers along 3 m at 50 kPa in loam (c = 5 kPa, φ = 28°): 2 × 0.05 × 3 × (5000 + (1 − sin φ) 50000 tan φ).
    let phi = 28f64.to_radians();
    let f = grouser_side_shear(
        Meters::new(0.05),
        Meters::new(3.0),
        Pascals::new(5_000.0),
        Pascals::new(50_000.0),
        Radians::new(phi),
    );
    let hand = 0.3 * (5_000.0 + (1.0 - phi.sin()) * 50_000.0 * phi.tan());
    assert!((f.value() - hand).abs() < 1e-9 * hand);
}
