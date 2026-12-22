use super::*;
use kn_units::{KilogramsPerSquareMeterSecond, Watts};
use kn_weather_synoptic::PrecipKind;

use crate::testing::still;

const LIT: Watts = Watts::new(55.0);

/// Half a 55 W filament's power on 0.04 m² of lens warms it, standing in still, dull air at −5 °C, by what the film outside
/// and the sky take from it: 687 W/m² over 5.7 + 3.8 v and 0.84 × 4 σ T³. The diode's 21 W/m² leaves it cold.
#[test]
fn a_filament_keeps_its_lens_warm_and_a_diode_does_not() {
    let air = Kelvin::from_celsius(-5.0).unwrap();
    let warmed = |light: Light, power: f64| {
        let mut lens = Lens::new(light, air);
        for _ in 0..3_600 {
            lens.step(&still(-5.0, 0.0), Watts::new(power), Seconds::new(1.0));
        }
        lens.glass().temperature().value() - air.value()
    };
    let (filament, diode, off) =
        (warmed(Light::Filament, 55.0), warmed(Light::Diode, 25.0), warmed(Light::Filament, 0.0));
    println!("{filament} {diode} {off}");
    assert!((30.0..60.0).contains(&filament) && (0.5..2.0).contains(&diode) && off.abs() < 0.1);
}

/// Twenty minutes at 20 m/s through 1 mm/h of dry snow at −5 °C: the filament's lens melts what lands, the diode's is covered, and
/// one with 30 W in its lens is clear. A quarter of an hour in 4 mm/h of freezing rain ices the diode's alone.
#[test]
fn snow_and_glaze_cover_a_cold_lens() {
    let after = |kind: PrecipKind, mm: f64, minutes: u32, light: Light| {
        let meets = Meets { falls: (kind, KilogramsPerSquareMeterSecond::new(mm / 3_600.0)), ..still(-5.0, 20.0) };
        let mut lens = Lens::new(light, Kelvin::from_celsius(-5.0).unwrap());
        for _ in 0..60 * minutes {
            lens.step(&meets, LIT, Seconds::new(1.0));
        }
        println!("{light:?} {:?} {:?}", lens.glass().temperature(), lens.glass().bears());
        lens.throws()
    };
    let heated = Light::Heated(Watts::new(30.0));
    for (kind, mm, minutes) in [(PrecipKind::DrySnow, 1.0, 20), (PrecipKind::FreezingRain, 4.0, 15)] {
        let [filament, diode, heated] =
            [Light::Filament, Light::Diode, heated].map(|light| after(kind, mm, minutes, light));
        println!("{kind:?}: {filament} {diode} {heated}");
        assert!(filament > 0.7 && heated > 0.7 && diode < 0.35, "{kind:?}: {filament} {diode} {heated}");
    }
}
