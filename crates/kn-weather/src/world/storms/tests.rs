//! A storm's shape by hand, and its strikes against Price & Rind over many seconds.

use kn_units::{JoulesPerKilogram, Kelvin, KilogramsPerSquareMeterSecond, Meters, Seconds};
use kn_weather_synoptic::{Ground, Sample};

use super::{Scene, storm, strikes};

fn stormy(energy: f64) -> Sample {
    Sample {
        energy: JoulesPerKilogram::new(energy),
        temperature: Kelvin::new(273.15 + 19.5).unwrap(),
        rate: KilogramsPerSquareMeterSecond::new(1.0e-3),
        ..Sample::default()
    }
}

/// 1400 J/kg of convective energy gives a top of 6 + 6 × 1000 / 2000 = 9 km, and 19.5 °C at the ground a 0 °C level
/// 19.5 / 6.5 = 3 km up, so 6 km of cold cloud; below 400 J/kg, or with no rain, there is no storm.
#[test]
fn a_storms_top_and_cold_cloud() {
    let mut weather = stormy(1_400.0);
    let cell = storm(&weather).unwrap();
    assert!((cell.top.value() - 9_000.0).abs() < 1e-9 && (cell.cold_depth.value() - 6_000.0).abs() < 1e-9);
    weather.energy = JoulesPerKilogram::new(300.0);
    assert!(storm(&weather).is_none());
    weather = stormy(1_400.0);
    weather.rate = KilogramsPerSquareMeterSecond::new(0.0);
    assert!(storm(&weather).is_none());
}

/// A 12 km top (2400 J/kg) over 20 °C ground has 12 − 3.077 = 8.923 km of cold cloud: 6.676 flashes a minute, of
/// which 1 / (1 + Z(8.923)) = 1 / 7.391 = 0.1353 strike the ground, and an 8 km cell holds 0.64 of a 100 km² storm.
/// Ten hours of one-second draws expect 10 × 60 × 6.676 × 0.1353 × 0.64 = 346.9 strikes (σ 18.6); they land within
/// four σ, and the same seconds strike alike twice.
#[test]
fn a_storm_strikes_at_price_and_rinds_rate() {
    let mut weather = stormy(2_400.0);
    weather.temperature = Kelvin::new(293.15).unwrap();
    let ground = Ground { height: Meters::new(100.0), coast: Meters::new(0.0) };
    let count = |second: u64| {
        let scene = Scene {
            seed: 11,
            second,
            cell: 7,
            centre: (Meters::new(4000.0), Meters::new(4000.0)),
            spacing: Meters::new(8000.0),
            targets: &[],
        };
        strikes(&weather, &ground, &scene, Seconds::new(1.0))
    };
    let total: usize = (0..36_000).map(|second| count(second).len()).sum();
    let total = f64::from(u32::try_from(total).unwrap());
    assert!((total - 346.9).abs() < 4.0 * 18.6, "{total}");
    let again: usize = (0..36_000).map(|second| count(second).len()).sum();
    assert_eq!(f64::from(u32::try_from(again).unwrap()), total);
    let landed = (0..36_000).flat_map(count).next().unwrap();
    assert!((landed.landed.height.value() - 100.0).abs() < 1e-9);
}
