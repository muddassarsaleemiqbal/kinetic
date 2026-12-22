//! WTH-12a: Gallaway's film depth on a road of 1.0 mm texture, a 7 m drainage path and a 2 % cross-slope. By hand,
//! 0.01487 × 1^0.11 × 7^0.43 × 25^0.59 × 0.02^−0.42 − 1 = 1.18592 − 1 = 0.186 mm at 25 mm/h and 1.78510 − 1 = 0.785 mm
//! at 50 mm/h (`weather-precip.md` WTH-12, 0.5 %); and the film, filled by that rain, settles on the same depth.

use kn_units::{KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Seconds};

use super::{Film, Road};

fn per_hour(mm: f64) -> KilogramsPerSquareMeterSecond {
    KilogramsPerSquareMeterSecond::new(mm / 3600.0)
}

#[test]
fn wth_12a_gallaway_film_depth() {
    let road = Road::default();
    for (rain, depth) in [(25.0, 0.186), (50.0, 0.785)] {
        let held = road.equilibrium(per_hour(rain)).value() * 1000.0;
        assert!((held - depth).abs() / depth < 0.005, "{rain} mm/h: {held} mm");
    }
}

#[test]
fn the_film_settles_on_gallaways_depth_and_sheds_the_rain() {
    let road = Road::default();
    let mut film = Film::default();
    let rain = per_hour(25.0);
    film.step(&road, Seconds::new(3600.0), rain, KilogramsPerSquareMeterSecond::new(0.0));
    let depth = film.above(&road).value() * 1000.0;
    assert!((depth - 0.186).abs() / 0.186 < 0.005, "{depth}");
    let runoff = film.step(&road, Seconds::new(600.0), rain, KilogramsPerSquareMeterSecond::new(0.0));
    assert!((runoff.value() - 25.0 / 6.0).abs() < 0.01, "{}", runoff.value());
}

/// After the rain the film drains to half the texture's depth, 0.5 kg/m², and no further.
#[test]
fn the_texture_holds_its_last_water() {
    let road = Road::default();
    let mut film = Film { water: KilogramsPerSquareMeter::new(1.5), ..Film::default() };
    film.step(&road, Seconds::new(7200.0), per_hour(0.0), KilogramsPerSquareMeterSecond::new(0.0));
    assert!((film.water.value() - 0.5).abs() < 0.01, "{}", film.water.value());
}

/// Half a millimetre of ice (0.4585 kg/m²) in a 1 mm texture leaves half of it for water: 0.7 mm of water stands 0.2 mm
/// over it. Ice that fills the texture carries its water on top and lets it run off to half of 0.05 mm.
#[test]
fn ice_takes_the_textures_place() {
    let road = Road::default();
    let (water, ice) = (KilogramsPerSquareMeter::new(0.7), KilogramsPerSquareMeter::new(0.4585));
    let film = Film { water, ice, ..Film::default() };
    assert!((film.above(&road).value() - 0.0002).abs() < 1e-9, "{}", film.above(&road).value());
    let mut sheet = Film { water, ice: KilogramsPerSquareMeter::new(2.0), ..Film::default() };
    assert!((sheet.above(&road).value() - 0.00065).abs() < 1e-9);
    sheet.step(&road, Seconds::new(7200.0), per_hour(0.0), KilogramsPerSquareMeterSecond::new(0.0));
    assert!((sheet.water.value() - 0.025).abs() < 0.002, "{}", sheet.water.value());
}
