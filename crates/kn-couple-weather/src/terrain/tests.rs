use super::*;
use crate::testing::sample;
use kn_units::{Kelvin, KilogramsPerSquareMeter};
use kn_weather_radiation::Column;
use kn_weather_surface::Film;

/// 7.2 mm/h of rain is 2 µm/s on the terrain, and the puddles dry at the road film's own rate; snow reaches the
/// terrain as no rain at all. Tolerance 1e-12 m/s.
#[test]
fn rain_falls_and_puddles_dry_as_the_film_does() {
    let sky = Sky {
        sunlight: kn_units::WattsPerSquareMeter::new(400.0),
        longwave: kn_units::WattsPerSquareMeter::new(300.0),
    };
    let wet = sample(12.0, PrecipKind::Rain, 7.2);
    let weather = terrain_weather(&wet, &sky);
    assert!((weather.rain.value() - 2e-6).abs() < 1e-12);
    assert!((weather.evaporation.value() - drying(&wet, &sky).value() / 1000.0).abs() < 1e-12);
    assert!(weather.evaporation.value() > 0.0);
    assert_eq!(terrain_weather(&sample(-3.0, PrecipKind::DrySnow, 7.2), &sky).rain.value(), 0.0);
}

/// 1.5 kg/m² of water on a road of 1 mm texture stands 0.5 mm above it, and 1.45 mm where 0.98 mm of ice fills all of that
/// texture but the 0.05 mm any face keeps; 0.917 kg/m² of ice and frost is 1 mm thick; the skin's −5 °C, in centikelvin. Exact to the nanometre.
#[test]
fn the_film_is_laid_in_nanometres() {
    let film = Film {
        water: KilogramsPerSquareMeter::new(1.5),
        ice: KilogramsPerSquareMeter::new(0.9),
        salt: KilogramsPerSquareMeter::new(0.0),
    };
    let mut column = Column::bridge(Kelvin::new(268.15).unwrap());
    column.wet.frost = KilogramsPerSquareMeter::new(0.017);
    let laid = road_film(&Surface::new(column.clone(), film), &Road::default());
    assert_eq!(laid, RoadFilm { water_nm: 1_450_000, ice_nm: 1_000_000, temperature_ck: 26_815 });
    column.wet.frost = KilogramsPerSquareMeter::new(0.0);
    let wet = Film { ice: KilogramsPerSquareMeter::new(0.0), ..film };
    assert_eq!(road_film(&Surface::new(column.clone(), wet), &Road::default()).water_nm, 500_000);
    let bare = road_film(&Surface::new(column, Film::default()), &Road::default());
    assert_eq!((bare.water_nm, bare.ice_nm), (0, 0));
}
