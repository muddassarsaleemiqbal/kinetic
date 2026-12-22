//! The grid: winds round a lone low and WTH-06's bit-identical grid over threads and skips.

use kn_units::{Kelvin, Meters, MetersPerSecond, Pascals, Seconds};

use crate::driver::{PressureSystem, Settings, SynopticDriver};
use crate::grid::{Grid, Ground, Lie, sample};

fn sea() -> Ground {
    Ground { height: Meters::new(0.0), coast: Meters::new(0.0) }
}

/// A lone −30 hPa low of R = 150 km at full depth over the map's centre: 100 km east of it the pressure is
/// 3000 (1 − e^(−2/9)) = 597.6 hPa below standard, the wind blows round the low counterclockwise (toward the
/// north) and backs toward it over the sea (a westward part), and rain falls only near the low and its fronts.
#[test]
fn wind_turns_round_a_low() {
    let system = PressureSystem {
        east: Meters::new(-136_000.0),
        north: Meters::new(64_000.0),
        born: Seconds::new(-20_000.0),
        life: Seconds::new(40_000.0),
        peak: Pascals::new(-3_000.0),
        radius: Meters::new(150_000.0),
        speed_east: MetersPerSecond::new(10.0),
        speed_north: MetersPerSecond::new(0.0),
    };
    let driver = SynopticDriver::with_systems(Settings::default(), vec![system]);
    let east =
        sample(&driver, Seconds::new(0.0), (Meters::new(164_000.0), Meters::new(64_000.0)), sea(), &Lie::default());
    let expected = 101_325.0 - 3_000.0 * (-100.0_f64 * 100.0 / (2.0 * 150.0 * 150.0)).exp();
    assert!((east.pressure.value() - expected).abs() < 0.5, "{}", east.pressure.value());
    assert!(east.wind.north.value() > 3.0 && east.wind.east.value() < 0.0, "{:?}", east.wind);
}

/// WTH-06, the grid: a 64² grid after 24 h is bit-identical on one thread and on ten, and whether the driver got
/// there by ticks or by one skip.
#[test]
fn wth_06_grid_is_bit_identical() {
    let settings = Settings { seed: 42, ..Settings::default() };
    let mut ticked = SynopticDriver::new(settings);
    let mut skipped = ticked.clone();
    for minute in 1..=1_440_u32 {
        ticked.advance_to(Seconds::new(60.0 * f64::from(minute)));
    }
    skipped.advance_to(Seconds::new(86_400.0));
    let grounds = (0..64 * 64)
        .map(|i: u32| Ground { height: Meters::new(f64::from(i % 64) * 20.0), coast: Meters::new(f64::from(i / 64)) })
        .collect::<Vec<_>>();
    let time = Seconds::new(86_400.0);
    let mut one = Grid::new(64, Meters::new(2_000.0), grounds.clone(), &ticked);
    one.evaluate(&ticked, time, 1);
    let mut ten = Grid::new(64, Meters::new(2_000.0), grounds, &skipped);
    ten.evaluate(&skipped, time, 10);
    assert_eq!(one.digest(), ten.digest());
    let middle = one.at(Meters::new(64_000.0), Meters::new(64_000.0)).unwrap();
    assert!(middle.pressure.value() > 92_000.0 && middle.visibility.value() > 0.0, "{middle:?}");
}

/// Air at 15 °C with a 14.6 °C dew point over a 14 °C sea is taken to 14.5 °C, where it holds 1,650 of its 1,661 Pa of vapour: 10.7 Pa over at 461.5 J/(kg·K) is
/// 0.081 g/m³ of fog. Half of it is gone in a 12.5 m/s wind, half again 2.5 km ashore, and there is none over a sea warmer than the dew point.
#[test]
fn sea_fog_hangs_in_air_cooled_over_the_water() {
    let at = |t: f64| Kelvin::from_celsius(t).unwrap();
    let fog = |water: f64, wind: f64, coast: f64| {
        1e3 * super::air::sea_fog((at(15.0), at(14.6)), at(water), wind, Meters::new(coast))
    };
    let hand = fog(14.0, 5.0, 0.0);
    assert!((hand - 0.081).abs() < 0.002, "{hand} g/m³");
    assert!(
        (fog(14.0, 12.5, 0.0) - 0.5 * hand).abs() < 1e-12 && (fog(14.0, 12.5, 2_500.0) - 0.25 * hand).abs() < 1e-12
    );
    assert!(fog(14.7, 5.0, 0.0) == 0.0);
}
