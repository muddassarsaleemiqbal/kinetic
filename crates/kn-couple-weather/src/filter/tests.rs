//! A pickup's air filter on the motorway in rain and in snow, and how it dries.

use super::*;
use crate::testing::sample;

/// A petrol V6 at a motorway cruise.
const CRUISE: CubicMetersPerSecond = CubicMetersPerSecond::new(0.06);
const FAST: MetersPerSecond = MetersPerSecond::new(28.0);

fn drive(filter: &mut WetFilter, weather: &Sample, minutes: u32) -> f64 {
    let step = |_| filter.step(weather, CRUISE, FAST, Seconds::new(1.0)).value();
    (0..60 * minutes).map(step).sum()
}

/// Dry snow of 5 mm of water an hour is 1.39 g in each m³ at 1 m/s of fall: 0.06 m³/s with nine tenths of it past the box is
/// 75 mg/s, 0.27 kg in an hour less what the dry share of the air takes up. That is over half of what packs it, and in a second
/// hour it is packed and pulls twelve times as hard. Rain as heavy leaves the paper damp at most.
#[test]
fn snow_packs_a_filter_that_rain_hardly_wets() {
    let mut snowy = WetFilter::pickup();
    let snow = sample(-6.0, PrecipKind::DrySnow, 5.0);
    drive(&mut snowy, &snow, 60);
    let [_, held] = snowy.holds();
    let hour = 0.9 * 5.0 / 3_600.0 * 0.06 * 3_600.0;
    assert!(held.value() < hour && held.value() > 0.6 * hour, "{} of {hour} kg", held.value());
    drive(&mut snowy, &snow, 90);
    assert!(snowy.restricts() > 11.0, "{}", snowy.restricts());
    let mut rainy = WetFilter::pickup();
    drive(&mut rainy, &sample(12.0, PrecipKind::Rain, 5.0), 150);
    assert!(rainy.restricts() < 1.1, "{} {:?}", rainy.restricts(), rainy.holds());
}

/// A soaked element pulls three times as hard and what more is thrown in goes through to the engine; the air dries it. At 20 °C and
/// 50 % the wet bulb is 13.7 °C, so each kilogram of air takes up 9.77 − 7.26 = 2.5 g: 0.071 kg/s of it takes the paper's 0.5 kg
/// above its last tenth in 46 min. Snow at 5 °C melts before it dries: 0.075 kg/s of air bring 377 W, 0.5 kg in 7.4 min.
#[test]
fn the_air_dries_and_thaws_it() {
    let mut wet = WetFilter::pickup();
    wet.splash(Kilograms::new(5.0));
    assert!((wet.restricts() - 3.0).abs() < 1e-12);
    let day = Sample { humidity: 0.5, ..sample(20.0, PrecipKind::None, 0.0) };
    let mut minutes = 0;
    while wet.holds()[0].value() > 0.055 {
        assert!(minutes < 200);
        drive(&mut wet, &day, 1);
        minutes += 1;
    }
    assert!((43..=52).contains(&minutes), "{minutes} min");
    let mut packed = WetFilter::pickup();
    drive(&mut packed, &sample(-6.0, PrecipKind::DrySnow, 20.0), 60);
    let mut thaws = 0;
    while packed.holds()[1].value() > 0.0 {
        assert!(thaws < 60);
        drive(&mut packed, &sample(5.0, PrecipKind::None, 0.0), 1);
        thaws += 1;
    }
    assert!((7..=9).contains(&thaws), "{thaws} min");
    assert!(packed.restricts() < 3.0 && packed.restricts() > 1.5, "{}", packed.restricts());
}
