use super::*;
use kn_units::{JoulesPerKilogram, KilogramsPerSquareMeterSecond};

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
