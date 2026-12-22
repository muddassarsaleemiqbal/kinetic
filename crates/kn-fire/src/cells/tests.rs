//! A cell against Larsson's tests.

use super::*;

const DT: f64 = 1.0 / 60.0;

fn burn(charge: f64, oxygen: f64, hot: f64) -> (f64, f64, f64, Venting) {
    let mut v = Venting::default();
    v.take(100.0, charge);
    let (mut heat, mut peak, mut gas) = (0.0, 0.0_f64, 0.0);
    for _ in 0..60 * 1_200 {
        let out = v.step(Kelvin::new(hot).unwrap(), false, oxygen, Seconds::new(DT));
        heat += out.heat.value() * DT;
        peak = peak.max(out.heat.value());
        gas += out.gas.value();
    }
    (heat / 100.0, peak / 100.0, gas, v)
}

/// A 100 Wh cell gives 47 kJ for each watt-hour at any charge, at a peak of 540 W/Wh full and 150 empty, inside the
/// tests' 17 to 75 kJ and 78 to 729 W, and 6 g of hydrogen fluoride.
#[test]
fn a_cell_burns_as_larssons_did() {
    let (full, empty) = (burn(1.0, 0.21, 950.0), burn(0.0, 0.21, 950.0));
    assert!((full.0 / 47e3 - 1.0).abs() < 1e-3 && (empty.0 / 47e3 - 1.0).abs() < 0.05, "{} {}", full.0, empty.0);
    assert!((full.1 / 540.0 - 1.0).abs() < 1e-3 && (empty.1 / 150.0 - 1.0).abs() < 1e-3, "{} {}", full.1, empty.1);
    assert!((full.3.fluoride.value() - 6e-3).abs() < 1e-5);
}

/// Without oxygen, or with nothing to light it, the same cell goes on venting: a third of a kilogram of gas, unburnt.
#[test]
fn a_smothered_cell_vents_all_the_same() {
    let (smothered, cool) = (burn(1.0, 0.12, 950.0), burn(1.0, 0.21, 600.0));
    for (heat, _, gas, v) in [smothered, cool] {
        assert!(heat <= 0.0 && (gas / 0.313 - 1.0).abs() < 0.01 && !v.burning, "{heat} {gas}");
    }
}
