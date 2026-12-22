use super::*;
use crate::testing::sample;
use kn_atmo::{AtmoQuery, sample_atmo};
use kn_units::{MetersPerSecond, Seconds};

fn air(weather: &AirWeather) -> Air<'static> {
    let mut air = Air {
        weather: SurfaceWeather::STANDARD,
        humidity: 0.0,
        wind10: DVec3::ZERO,
        roughness: Meters::new(0.03),
        high_sigma: MetersPerSecond::new(0.0),
        decks: Default::default(),
        cloud: Cloud::default(),
        shelters: &[],
        gusts: &[],
        bursts: &[],
        field: None,
        emitters: &[],
        vortices: &[],
    };
    weather.apply(&mut air);
    air
}

/// `kn-atmo` reads back the weather's own temperature at the ground it was solved for, from sea level to a high
/// pass, and its sea-level pressure: the inversion of ISO 2533's lapse with the tapering offset. Tolerance 1 mK.
#[test]
fn the_air_reads_the_weathers_temperature_at_the_ground() {
    for ground in [0.0, 350.0, 1800.0, 4200.0] {
        let weather = air_weather(&sample(-6.0, PrecipKind::None, 0.0), Meters::new(ground));
        let query = AtmoQuery {
            pos: DVec3::new(0.0, ground, 0.0),
            terrain_y: Meters::new(ground),
            orography: kn_atmo::wind::Orography::default(),
            char_span: Meters::new(1.0),
            exclude_emitter: None,
        };
        let at = sample_atmo(&air(&weather), &query, Seconds::ZERO);
        assert!((at.temperature.value() - 267.15).abs() < 1e-3, "{ground} m: {} K", at.temperature.value());
        assert!((weather.weather.pressure_offset.value() + 1525.0).abs() < 1e-9);
        assert!(at.relative_humidity > 0.89 && at.relative_humidity < 0.91);
    }
}

/// The wind turns into the world's axes (+x east, −z north), and 5 mm/h of freezing rain carries Best's
/// 67 × 5^0.846 = 261.5 mg/m³ in Marshall–Palmer drops of 3.67 / (4.1 × 5^−0.21) = 1.255 mm; snow carries none.
/// Tolerance 0.1 %.
#[test]
fn the_wind_turns_and_rain_carries_water() {
    let weather = air_weather(&sample(-2.0, PrecipKind::FreezingRain, 5.0), Meters::new(100.0));
    assert_eq!(weather.wind10, DVec3::new(6.0, 0.0, 8.0));
    let water = weather.cloud.water.value();
    assert!((water - 261.5e-6).abs() < 261.5e-6 * 1e-3, "{water} kg/m³");
    let drop = weather.cloud.droplet.value();
    assert!((drop - 1.2551e-3).abs() < 1.2551e-3 * 1e-3, "{drop} m");
    let snow = air_weather(&sample(-2.0, PrecipKind::DrySnow, 5.0), Meters::new(100.0));
    assert_eq!(snow.cloud, Cloud::default());
}

/// Low cloud somewhere on the map over 300 m of land, on a day of −3 °C there: flown into, 1.9 km up at −15 °C, it holds supercooled water, its path of 0.2 kg/m² over
/// the deck's depth and `(T + 40) / 40` of that still liquid; under it there is none.
#[test]
fn a_winter_cloud_ices_what_flies_into_it() {
    use kn_weather::Globe;
    use kn_weather_synoptic::{Ground, Settings};
    let land = Ground { height: Meters::new(300.0), coast: Meters::new(60_000.0) };
    let mut weather =
        WeatherWorld::new(Settings::default(), Globe::default(), 32, Meters::new(4_000.0), vec![land; 1_024]);
    let mut found = None;
    for hours in 0..48 {
        weather.skip(Seconds::new(3_600.0 * f64::from(hours)), 1);
        for step in 1..30 {
            let at = (Meters::new(4_000.0 * f64::from(step)), Meters::new(60_000.0));
            if let [Some(low), ..] = weather.overhead(at.0, at.1) {
                found = Some((at, low));
            }
        }
        if found.is_some() {
            break;
        }
    }
    let (at, low) = found.unwrap();
    let mut day = weather.weather(at.0, at.1).unwrap();
    (day.temperature, day.kind) = (kn_units::Kelvin::new(270.15).unwrap(), PrecipKind::None);
    let laid = under_decks(air_weather(&day, land.height), &weather, at, land.height);
    let over = |up: f64| {
        let query = AtmoQuery {
            pos: DVec3::Y * (land.height.value() + up),
            terrain_y: land.height,
            orography: kn_atmo::wind::Orography::FLAT,
            char_span: Meters::ZERO,
            exclude_emitter: None,
        };
        sample_atmo(&air(&laid), &query, Seconds::new(0.0))
    };
    let (inside, under) = (over(1_900.0), over(low.base.value() - 20.0));
    let liquid = (inside.temperature.value() - 233.15) / 40.0;
    let hand = 0.2 / (2_000.0 - low.base.value()) * liquid;
    assert!((inside.water.value() / hand - 1.0).abs() < 1e-9 && hand > 5e-5, "{inside:?} {hand}");
    assert_eq!((under.water.value(), inside.droplet.value()), (0.0, 20e-6));
}
