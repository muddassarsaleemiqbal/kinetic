use super::*;
use crate::air::TOWN;
use kn_units::{Kelvin, KilogramsPerSquareMeterSecond};

fn water(amount: f64, salt: f64, silt: f64) -> Water {
    Water { amount: KilogramsPerSquareMeter::new(amount), salt, silt }
}

fn air(humidity: f64) -> Air {
    Air {
        temperature: Kelvin::new(278.15).unwrap(),
        humidity,
        sulphur: TOWN,
        salt: KilogramsPerSquareMeterSecond::new(0.0),
    }
}

/// A winter drive throws a millimetre of 5 % brine and 10 % mud over an underbody: it keeps the brine's 5 g/m² (0.1 mm
/// of it) and `2 (1 − e^(−1/20))` = 97.5 g/m² of mud, a second mm 190 g/m². Damp air then rusts it as unwashed salted mud, C5,
/// and dry air as clean; 1 mm of clean rain rinses the salt to `e^(−10)` of itself, though the mud stays.
#[test]
fn salted_mud_rusts_a_car_until_it_is_washed_off() {
    let mut under = Grime::default();
    under.wet(&water(1.0, 0.05, 0.1));
    let [_, mud, salt, _] = under.layers().map(|m| m.value());
    assert!((salt - 5e-3 * (1.0 - libm::exp(-10.0))).abs() < 1e-12 && (mud - 0.097_541).abs() < 1e-6, "{salt} {mud}");
    assert_eq!(under.class(&air(0.8), false), Class::C4);
    under.wet(&water(1.0, 0.05, 0.1));
    assert_eq!(under.class(&air(0.8), false), Class::C5);
    assert_eq!(under.class(&air(0.6), false), air(0.6).class());
    under.wet(&water(1.0, 0.0, 0.0));
    let [_, mud, salt, _] = under.layers().map(|m| m.value());
    assert!(salt < 3e-7 && mud > 0.17, "{salt} {mud}");
    assert_eq!(under.class(&air(0.8), false), air(0.8).class());
    under.jet(KilogramsPerSquareMeter::new(5.0));
    assert!(under.looks().mud < 3e-3);
}

/// A shower of 5 mm takes 92 % of the dust and a tenth of the soot; a Florida year of sun half the gloss.
#[test]
fn rain_takes_dust_before_soot_and_sun_the_gloss() {
    let mut roof = Grime::default();
    roof.settle(KilogramsPerSquareMeter::new(0.02), KilogramsPerSquareMeter::new(0.002));
    let dirty = roof.looks();
    assert!((dirty.dust - 0.632).abs() < 1e-3 && (dirty.soot - 0.632).abs() < 1e-3, "{dirty:?}");
    roof.wet(&water(5.0, 0.0, 0.0));
    let [dust, _, _, soot] = roof.layers().map(|m| m.value());
    assert!((dust / 0.02 - libm::exp(-2.5)).abs() < 1e-12 && (soot / 0.002 - libm::exp(-0.1)).abs() < 1e-12);
    roof.sunned(WattsPerSquareMeter::new(28.0), Seconds::new(1e7));
    assert!((roof.looks().faded - 0.5).abs() < 1e-12);
}
