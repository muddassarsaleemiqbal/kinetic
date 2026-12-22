use super::*;
use kn_units::Kelvin;
use kn_weather_synoptic::{Calendar, Ground, Settings, SynopticDriver};

/// A coast running north, the sea west of it: a 10 m/s wind off the sea lands 630 mg/(m²·d) at the water's edge and
/// `e^(−10/5)` of it 10 km inland, and one off the land none; there the air is C4 at the shore and C3 at 10 km by a mean
/// 6 m/s at 10 °C and 80 %.
#[test]
fn the_seas_wind_salts_the_land_behind_the_coast_and_a_land_wind_does_not() {
    let grounds = (0..128 * 128u32)
        .map(|i| Ground { height: Meters::new(0.0), coast: Meters::new(500.0 * (f64::from(i % 128) - 15.5)) })
        .collect();
    let settings = Settings { seed: 1, calendar: Calendar::default(), mild: true, world: Meters::new(64_000.0) };
    let grid = Grid::new(128, Meters::new(500.0), grounds, &SynopticDriver::with_systems(settings, Vec::new()));
    let at = |east: f64| (Meters::new(east), Meters::new(32_000.0));
    let daily = |east: f64, wind: DVec3| sea_salt(&grid, at(east), wind).value() * 86_400.0 * 1e6;
    let west = DVec3::X * 10.0;
    assert!((daily(7_000.0, west) / 630.0 - 1.0).abs() < 1e-9);
    let inland = daily(18_000.0, west);
    assert!((inland / (630.0 * libm::exp(-2.0)) - 1.0).abs() < 0.06, "{inland} mg/(m²·d)");
    assert!(daily(18_000.0, -west) < 1.0);
    let class = |east: f64| {
        let salt = sea_salt(&grid, at(east), DVec3::X * 6.0);
        Air { temperature: Kelvin::new(283.15).unwrap(), humidity: 0.8, sulphur: TOWN, salt }.class()
    };
    assert_eq!([class(7_000.0), class(18_000.0)], [kn_corrosion::Class::C4, kn_corrosion::Class::C3]);
}

/// 1 km through 1 mm of water with 50 g/m² of salt in it throws 0.525 kg on each square metre, 4.8 % salt.
#[test]
fn a_salted_road_sprays_its_brine_under_a_car() {
    let film = Film {
        water: KilogramsPerSquareMeter::new(1.0),
        ice: KilogramsPerSquareMeter::new(0.0),
        salt: KilogramsPerSquareMeter::new(0.05),
    };
    let spray = road_spray(&film, Meters::new(1_000.0));
    assert!((spray.amount.value() - 0.525).abs() < 1e-12 && (spray.salt - 0.05 / 1.05).abs() < 1e-12, "{spray:?}");
}
