//! A flame in the wind, by hand.

use super::*;

/// IMP-07's 623 kW over 0.798 m: `ṁ″ = 623e3 / 34e6 / 0.5` = 0.0367 kg/(m²·s), `(g ṁ″ D / ρ)^(1/3)` = 0.621 m/s, so at
/// 5 m/s `u*` = 8.05 and it leans to `acos(1/√8.05)` = 69.4°; at half a metre a second it stands.
#[test]
fn it_leans_by_the_wind() {
    let at = |u: f64| Flame::new(DVec3::ZERO, Watts::new(623.25e3), 0.7979, DVec3::X * u);
    let tip = at(5.0).tip();
    let lean = det::atan2(tip.x, tip.y).to_degrees();
    assert!((lean - 69.4).abs() < 0.3 && (tip.length() - 2.269).abs() < 0.01, "{lean} {tip}");
    assert!(at(0.5).tip().x.abs() < 1e-12);
}

/// Three metres off the same fire in still air a wall takes Modak's flux from the flame's middle, `0.3 Q̇ / (4π R²)` with
/// `R² = 9 + 1.13²`; downwind of it leaning over, more than twice that, and upwind less. In the flame it takes what tests
/// have an engulfed thing take, 50 to 150 kW/m².
#[test]
fn downwind_is_hotter() {
    let q = Watts::new(623.25e3);
    let still = Flame::new(DVec3::ZERO, q, 0.7979, DVec3::ZERO);
    let by_hand = 0.3 * 623.25e3 / (4.0 * PI * (9.0 + 1.1345 * 1.1345));
    let side = still.flux(DVec3::X * 3.0);
    assert!((side / by_hand - 1.0).abs() < 0.01, "{side} {by_hand}");
    let blown = Flame::new(DVec3::ZERO, q, 0.7979, DVec3::X * 5.0);
    let (down, up) = (blown.flux(DVec3::X * 3.0), blown.flux(DVec3::X * -3.0));
    assert!(down > 2.0 * side && up < 0.8 * side, "{down} {side} {up}");
    let inside = still.flux(DVec3::Y * 0.5);
    assert!((50e3..150e3).contains(&inside) && still.touches(DVec3::Y * 0.5, 0.0), "{inside}");
    assert!(!still.touches(DVec3::X * 3.0, 0.15) && still.gas(DVec3::X * 3.0).value() < 294.0);
}
