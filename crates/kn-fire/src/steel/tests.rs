//! Steel in a fire, against EN 1993-1-2's own numbers and the heating formula worked by hand.

use kn_units::{Kelvin, Seconds};

use super::{Exposure, Member, modulus_reduction, specific_heat, yield_reduction};

/// A temperature in °C.
fn celsius(c: f64) -> Kelvin {
    Kelvin::from_celsius(c).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

/// Table 3.1's rows exactly, and halfway between 500 and 600 °C: k_y 0.625 and k_E 0.455; none left at 1200 °C.
#[test]
fn steel_softens_by_en_1993_1_2_table_3_1() {
    for (c, ky, ke) in [(400.0, 1.0, 0.7), (500.0, 0.78, 0.6), (600.0, 0.47, 0.31), (700.0, 0.23, 0.13)] {
        assert!((yield_reduction(celsius(c)) - ky).abs() < 1e-12, "k_y at {c}");
        assert!((modulus_reduction(celsius(c)) - ke).abs() < 1e-12, "k_E at {c}");
    }
    assert!((yield_reduction(celsius(550.0)) - 0.625).abs() < 1e-12);
    assert!((modulus_reduction(celsius(550.0)) - 0.455).abs() < 1e-12);
    assert!(yield_reduction(celsius(1250.0)).abs() < 1e-12);
    assert!((yield_reduction(celsius(15.0)) - 1.0).abs() < 1e-12);
}

/// §3.4.1.2's specific heat: 439.8 J/(kg·K) at 20 °C, 5000 J/(kg·K) at its 735 °C peak, both branches meeting at
/// 600 °C within 0.1 %.
#[test]
fn steel_specific_heat_peaks_at_its_phase_change() {
    assert!((specific_heat(20.0) - 439.8).abs() < 0.1, "{}", specific_heat(20.0));
    assert!((specific_heat(735.0) - 5000.0).abs() < 1e-9, "{}", specific_heat(735.0));
    assert!((specific_heat(599.999) / specific_heat(600.0) - 1.0).abs() < 1e-3);
}

/// ISO 834 at 60 minutes is 945 °C (EN 1991-1-2 §3.2.1: 20 + 345 log₁₀ 481).
#[test]
fn the_standard_fire_is_945_degrees_at_an_hour() {
    let gas = Exposure::Standard.celsius(Seconds::new(3600.0));
    assert!((gas - 945.3).abs() < 0.1, "{gas}");
}

/// One step by hand: a member of A_m/V 200 1/m at 20 °C in gas at 1000 °C for 1 s takes ḣ = 25 × 980 + 0.7 σ
/// (1273⁴ − 293⁴) = 128 437 W/m² and rises 200 × 128 437 / (439.8 × 7850) = 7.44 K, within 0.5 %.
#[test]
fn a_member_heats_by_the_net_flux_on_its_surface() {
    let mut member = Member { section_factor: 200.0, shadow: 1.0, temperature: celsius(20.0) };
    let gas = Exposure::Gas(celsius(1000.0));
    member.heat(gas, Seconds::new(0.0), Seconds::new(1.0));
    let rise = member.temperature.to_celsius() - 20.0;
    assert!((rise / 7.44 - 1.0).abs() < 0.005, "rise {rise}");
}

/// IMP-07's steel: an unprotected box beam (A_m/V 200 1/m) in the standard fire, stepped at 2 s, passes 550 °C, and
/// then keeps 0.625 of its yield strength or less; it never runs ahead of the gas.
#[test]
fn imp_07_an_unprotected_beam_passes_550_degrees_and_softens() {
    let mut member = Member { section_factor: 200.0, shadow: 1.0, temperature: celsius(20.0) };
    let dt = Seconds::new(2.0);
    let mut time = 0.0;
    while member.temperature.to_celsius() < 550.0 && time < 3600.0 {
        member.heat(Exposure::Standard, Seconds::new(time), dt);
        time += 2.0;
        assert!(member.temperature.to_celsius() <= Exposure::Standard.celsius(Seconds::new(time)) + 1e-9);
    }
    assert!(time < 3600.0, "never reached 550 °C");
    assert!(member.yield_strength(355e6) <= 0.625 * 355e6 + 1.0);
}
