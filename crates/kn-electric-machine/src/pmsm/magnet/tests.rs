//! The magnets' limit against figures worked by hand from Arnold Magnetic Technologies' N38UH data sheet.

use super::Magnet;

/// N38UH (Arnold Magnetic Technologies, sintered neodymium catalogue, 2015): 1.26 T, at least 1,990 kA/m, −0.12 and −0.51 %
/// a kelvin from 20 to 180 °C; a recoil permeability of 1.05 (usual of the material), working at 0.8 of its remanence
/// with 0.7 of the stator's flux through it (estimates).
fn n38uh() -> Magnet {
    Magnet {
        remanence: 1.26,
        coercivity: 1.99e6,
        coefficients: (-0.0012, -0.0051),
        recoil: 1.05,
        working: 0.8,
        linked: 0.7,
    }
}

/// At 150 °C the coercivity is 1,990 × 0.337 = 670.6 kA/m, whose `μ₀ μ_r H` is 0.8849 T; the remanence 1.26 × 0.844 =
/// 1.0634 T, a fifth of which is 0.2127 T. So with no current the magnet holds 4.16 of itself, and it is on the edge with
/// the current taking 0.9527 of its own flux at 20 °C: `(0.8849 − 0.2127) / (1.008 × 0.7)`.
#[test]
fn a_hot_magnet_holds_against_so_much_current() {
    let m = n38uh();
    assert!((m.holds(150.0, 0.0) - 4.160).abs() < 2e-3, "{}", m.holds(150.0, 0.0));
    assert!((m.holds(150.0, -0.9527) - 1.0).abs() < 2e-3, "{}", m.holds(150.0, -0.9527));
    assert!(m.holds(20.0, -2.0) > 1.0, "cold, it holds against twice its own flux: {}", m.holds(20.0, -2.0));
    assert_eq!(m.holds(300.0, -1.0).to_bits(), 0.0_f64.to_bits(), "past its coercivity's end nothing holds");
}
