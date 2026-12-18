//! A cell of ground under an hour of 25 mm/h rain in saturated still air with no light holds Gallaway's 0.186 mm above
//! its texture (WTH-12a through the facade); one under an hour of 7.5 mm/h snow at −5 °C holds 7.5 kg/m² at the fresh
//! density, 75.36 kg/m³, within the settling of that hour (under 0.5 %).

use kn_units::{Kelvin, KilogramsPerSquareMeterSecond, Seconds};
use kn_weather_surface::Road;
use kn_weather_synoptic::{PrecipKind, Sample};

use super::{Cover, Sky};

fn weather(kind: PrecipKind, mm_per_hour: f64, celsius: f64) -> Sample {
    Sample {
        rate: KilogramsPerSquareMeterSecond::new(mm_per_hour / 3600.0),
        kind,
        temperature: Kelvin::new(273.15 + celsius).unwrap(),
        humidity: 1.0,
        ..Sample::default()
    }
}

/// Still, dark, saturated air: the sky gives back what the surface sends out at the air's temperature.
fn sky_for(celsius: f64) -> Sky {
    let t: f64 = 273.15 + celsius;
    Sky { longwave: kn_units::WattsPerSquareMeter::new(5.670_374_419e-8 * t * t * t * t), ..Sky::default() }
}

#[test]
fn rain_wets_the_road_to_gallaways_depth() {
    let mut cover = Cover::default();
    let road = Road::default();
    let rain = weather(PrecipKind::Rain, 25.0, 10.0);
    for _ in 0..3600 {
        cover.step(&rain, &sky_for(10.0), &road, Seconds::new(1.0));
    }
    let depth = cover.film.above(&road).value() * 1000.0;
    assert!((depth - 0.186).abs() / 0.186 < 0.005, "{depth}");
}

#[test]
fn snow_builds_a_pack() {
    let mut cover = Cover::default();
    let snow = weather(PrecipKind::DrySnow, 7.5, -5.0);
    for _ in 0..60 {
        cover.step(&snow, &sky_for(-5.0), &Road::default(), Seconds::new(60.0));
    }
    assert!((cover.snow.water.value() - 7.5).abs() < 1e-9, "{}", cover.snow.water.value());
    let density = cover.snow.density.value();
    assert!((density - 75.36).abs() / 75.36 < 0.005, "{density}");
    assert!(cover.film.water.value() == 0.0);
}
