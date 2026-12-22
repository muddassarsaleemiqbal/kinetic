//! The slab against the deep body's own solution, and its heat balance.

use super::*;

const STEP: f64 = 1.0 / 240.0;

/// A steady 1.2 MW/m² for 2 s into 60 mm of iron: the heat has reached some 2 √(α t) = 11 mm, so the face runs over its
/// start by a deep body's `2 q √(t / (π k ρ c))`, 143 K, within 3 %.
#[test]
fn the_face_heats_as_a_deep_body_does() {
    let start = Kelvin::new(300.0).unwrap();
    let mut iron = Iron::new(SquareMeters::new(0.05), Meters::new(0.060), start);
    let flux = 1.2e6;
    for _ in 0..480 {
        iron.step(flux * 0.05 * STEP, start, 0.0, STEP);
    }
    let want = 2.0 * flux * (2.0 / (core::f64::consts::PI * IRON.0 * IRON.1 * IRON.2)).sqrt();
    let got = iron.face().value() - 300.0;
    assert!((got / want - 1.0).abs() < 0.03, "{got} K against {want} K");
}

/// What goes in stays in or goes to the air, to rounding, and a hot slab ends at the air's temperature.
#[test]
fn its_heat_balances() {
    let (air, start) = (Kelvin::new(300.0).unwrap(), Kelvin::new(420.0).unwrap());
    let mut iron = Iron::new(SquareMeters::new(0.05), Meters::new(0.015), start);
    let (before, mut given, mut put) = (iron.heat(), 0.0, 0.0);
    for k in 0..4800 {
        let heat = if k < 1000 { 90.0 } else { 0.0 };
        put += heat;
        given += iron.step(heat, air, 40.0, STEP);
    }
    let left = iron.heat() - before;
    assert!((put - given - left).abs() < 1e-6 * put, "in {put}, out {given}, kept {left}");
    for _ in 0..4000 {
        iron.step(0.0, air, 200.0, 1.0);
    }
    assert!((iron.mean() - 300.0).abs() < 0.01, "{}", iron.mean());
}
