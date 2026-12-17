use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared};

use super::beverloo::{BEVERLOO_C, BEVERLOO_K, circular_discharge, slot_discharge};

#[test]
fn beverloo_flow_by_hand() {
    let g = MetersPerSecondSquared::new(9.80665);
    let bulk = KilogramsPerCubicMeter::new(1600.0);
    // A 10 cm opening, 1 mm grains: 0.60 × 1600 × √9.80665 × (0.1 − 0.0014)^2.5 = 9.18 kg/s.
    let w = circular_discharge(bulk, g, Meters::new(0.1), Meters::new(0.001)).value();
    let hand = BEVERLOO_C * 1600.0 * 9.80665f64.sqrt() * (0.1 - BEVERLOO_K * 0.001).powf(2.5);
    assert!((w - hand).abs() < 1e-12 * hand && (w - 9.18).abs() < 0.01, "{w}");
    // Flow scales as (D − kd)^2.5: an opening twice as wide (less kd) flows 2^2.5 times as much, to the kd shift.
    let w2 = circular_discharge(bulk, g, Meters::new(0.2 - 0.0014), Meters::new(0.001)).value();
    assert!((w2 / w - 2f64.powf(2.5)).abs() < 1e-12);
    // Openings that arch flow nothing.
    assert_eq!(circular_discharge(bulk, g, Meters::new(0.001), Meters::new(0.001)).value(), 0.0);
    // A slot is linear in its length.
    let s1 = slot_discharge(1.0, bulk, g, Meters::new(1.0 + 0.0014), Meters::new(0.2), Meters::new(0.001)).value();
    let s2 = slot_discharge(1.0, bulk, g, Meters::new(2.0 + 0.0014), Meters::new(0.2), Meters::new(0.001)).value();
    assert!((s2 / s1 - 2.0).abs() < 1e-12);
}
