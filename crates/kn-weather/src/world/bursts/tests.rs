use super::*;

/// An 8 km cell holds 0.64 of a 100 km² storm, so 36,000 draws of 10 s expect 36,000 × 10 / 1,800 × 0.64 = 128 bursts (σ 11.3).
/// Fed by 1,200 J/kg their median is 11 m/s; the median of 128 log-normal draws of spread 0.35 stands within
/// 4 × 1.253 × 0.35 / √128 = 0.155 of it in the logarithm. With no storm none falls.
#[test]
fn a_storm_lets_its_share_of_bursts_fall() {
    let mut weather = Sample {
        energy: JoulesPerKilogram::new(FED),
        rate: KilogramsPerSquareMeterSecond::new(1.0e-3),
        ..Sample::default()
    };
    let falls = |weather: &Sample| {
        let scene = |second: u64| Scene {
            seed: 5,
            second,
            cell: 9,
            centre: (Meters::new(4_000.0), Meters::new(4_000.0)),
            spacing: Meters::new(8_000.0),
            targets: &[],
        };
        (0..36_000).filter_map(|n| burst(weather, &scene(n), Seconds::new(10.0))).map(|b| b.peak.value()).collect()
    };
    let mut peaks: Vec<f64> = falls(&weather);
    let count = f64::from(u32::try_from(peaks.len()).unwrap());
    assert!((count - 128.0).abs() < 4.0 * 11.3, "{count}");
    peaks.sort_by(f64::total_cmp);
    let median = peaks[peaks.len() / 2];
    assert!((median / MEDIAN).ln().abs() < 0.155, "{median} m/s");
    weather.energy = JoulesPerKilogram::new(300.0);
    assert!(falls(&weather).is_empty());
}

/// A 1 m stone would fall at `√(4 × 900 g / (3 × 1.2 × 0.6))` = 127.8 m/s, so 25 mm falls at 20.2 m/s. A storm of 1,600 J/kg
/// lifts at `½ √3 200` = 28.28 m/s and carries stones of 49 mm; one of 1,000 J/kg none. In the shaft's middle, halfway
/// through its fall and moved along with its storm, 60 mm/h comes down, `1/e` of it 500 m off, and none after five minutes.
#[test]
fn a_strong_storm_hails_in_its_shaft() {
    assert!((falling(Meters::new(0.025)).value() - 20.21).abs() < 0.01);
    let most = largest(JoulesPerKilogram::new(1_600.0));
    assert!((most.value() - 0.0490).abs() < 1e-4, "{most}");
    assert_eq!(largest(JoulesPerKilogram::new(1_000.0)), Meters::ZERO);
    let burst = Burst {
        east: Meters::new(1_000.0),
        north: Meters::new(0.0),
        born: Seconds::new(100.0),
        peak: MetersPerSecond::new(15.0),
        moves: (MetersPerSecond::new(10.0), MetersPerSecond::new(0.0)),
        hail: most,
    };
    let rate = |east: f64, now: f64| {
        let fall = burst.hails((Meters::new(east), Meters::new(0.0)), Seconds::new(now));
        fall.map_or(0.0, |f| f.rate.value() * 3_600.0)
    };
    assert!((rate(2_500.0, 250.0) - 60.0).abs() < 1e-9);
    assert!((rate(3_000.0, 250.0) - 60.0 / core::f64::consts::E).abs() < 1e-9);
    assert!(rate(4_100.0, 401.0) == 0.0);
}
