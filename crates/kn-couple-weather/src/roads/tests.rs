use super::*;
use kn_units::{MetersPerSecond, Pascals, WattsPerSquareMeter};
use kn_weather::Globe;
use kn_weather_radiation::moist::saturation_ice;
use kn_weather_synoptic::climate::DAY;
use kn_weather_synoptic::{Calendar, Ground, Settings};

fn mass(value: f64) -> KilogramsPerSquareMeter {
    KilogramsPerSquareMeter::new(value)
}

/// WTH-14 on a whole deck: 0.5 kg/m² of water (inside the texture, so none drains) on a bridge at −3 °C, in air and
/// under a sky at −3 °C saturated over ice. Bare, it freezes whole in twelve hours: its 167 kJ/m² are 0.33 K of the deck's
/// 507 kJ/(m²·K), and less than 0.02 kg/m² dries off it while they hold its skin near 0 °C. With 0.041 kg/m² of salt, 7.58 % of the brine, it freezes at −5 °C and stays liquid.
#[test]
fn salt_keeps_a_deck_wet_where_bare_water_freezes() {
    let cold = Kelvin::new(270.15).unwrap();
    let none = KilogramsPerSquareMeterSecond::new(0.0);
    let around = Surroundings {
        sunlight: WattsPerSquareMeter::new(0.0),
        longwave: WattsPerSquareMeter::new(5.670_374_419e-8 * 270.15_f64.powi(4)),
        air: cold,
        vapour: saturation_ice(cold),
        pressure: Pascals::new(101_325.0),
        wind: MetersPerSecond::new(2.0),
        rain: none,
    };
    let after = |salt: f64| {
        let film = Film { water: mass(0.5), ice: mass(0.0), salt: mass(salt) };
        let mut deck = Surface::new(Column::bridge(cold), film);
        (0..720).for_each(|_| deck.step(&Road::default(), Seconds::new(60.0), &around, none));
        *deck.film()
    };
    let (bare, salted) = (after(0.0), after(0.041));
    assert!(bare.water.value() == 0.0 && (bare.ice.value() - 0.5).abs() < 0.02, "{bare:?}");
    assert!(salted.ice.value() == 0.0 && (salted.water.value() - 0.5).abs() < 0.01, "{salted:?}");
}

/// The terrain's roads are the sky's: on a summer noon the asphalt stands well above its air, at its day's end a bridge
/// deck has cooled below the road beside it, and a cell nobody asked for is forgotten.
#[test]
fn a_road_is_hot_at_noon_and_a_bridge_cools_first() {
    let ground = Ground { height: Meters::new(20.0), coast: Meters::new(30_000.0) };
    // A year of four days, its third day's noon in mid-August.
    let settings = Settings { calendar: Calendar { season_days: 1.0 }, ..Settings::default() };
    let mut weather = WeatherWorld::new(settings, Globe::default(), 16, Meters::new(8_000.0), vec![ground; 256]);
    let at = (Meters::new(60_000.0), Meters::new(60_000.0));
    let mut roads = Roads::new(Road::default());
    let mut look = |hour: f64| {
        let now = Seconds::new((48.0 + hour) * DAY / 24.0);
        weather.skip(now, 1);
        roads.step(&weather, now);
        let air = weather.weather(at.0, at.1).unwrap().temperature.value();
        let stretch = roads.at(&weather, at.0, at.1).unwrap();
        (air, stretch.road.temperature().value(), stretch.bridge.temperature().value())
    };
    let (air, road, _) = look(12.0);
    assert!(road > air + 8.0, "road {road} K in air at {air} K");
    let (_, road, bridge) = look(27.0);
    assert!(bridge < road, "bridge {bridge} K, road {road} K");
    let later = Seconds::new(4.0 * DAY);
    roads.step(&weather, later);
    roads.step(&weather, later);
    assert!(roads.cells.is_empty());
}
