//! IMP-07's heat release, by hand.

use kn_units::SquareMeters;

use super::{Fuel, Pool};

/// IMP-07: a 0.5 m² diesel pool. By hand: D = √(4A/π) = 0.7979 m, 1 − e^(−2.1 D) = 0.81277, ṁ = 0.045 × 0.81277 ×
/// 0.5 = 0.018287 kg/s and Q̇ = 0.80 × ṁ × 42.6 MJ/kg = 623.2 kW, within 2 %. (The design's 680 kW does not follow
/// from its own constants; §413.)
#[test]
fn imp_07_a_diesel_pool_burns_at_babrauskas_rate() {
    let pool = Pool { fuel: Fuel::DIESEL, area: SquareMeters::new(0.5) };
    let rate = pool.burning_rate();
    assert!((rate / 0.018_287 - 1.0).abs() < 0.02, "ṁ {rate}");
    let heat = pool.heat_release().value();
    assert!((heat / 623.2e3 - 1.0).abs() < 0.02, "Q̇ {heat}");
}

/// A pool too small to see through burns far below its large-pool rate, and a large one at it: a 1 cm² pool at
/// (1 − e^(−2.1 × 0.0113)) = 2.3 % and a 100 m² pool at (1 − e^(−23.7)), the full rate, by hand within 1 %.
#[test]
fn a_pool_burns_at_its_large_pool_rate_only_when_large() {
    let small = Pool { fuel: Fuel::PETROL, area: SquareMeters::new(1e-4) };
    let large = Pool { fuel: Fuel::PETROL, area: SquareMeters::new(100.0) };
    let per_area = |p: &Pool| p.burning_rate() / p.area.value();
    assert!((per_area(&small) / (0.055 * 0.023_42) - 1.0).abs() < 0.01, "{}", per_area(&small));
    assert!((per_area(&large) / 0.055 - 1.0).abs() < 0.01, "{}", per_area(&large));
}
