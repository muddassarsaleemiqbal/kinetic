//! An iced span against the change-of-state equation and a heat balance by hand.

use kn_units::{Amps, Kelvin, Meters, MetersPerSecond, Seconds};
use kn_weather_synoptic::PrecipKind;

use super::{Conductor, Overhead};
use crate::testing::sample;

/// A 100 m span of Rabbit strung at 3 670 N. Bare in still air at 15 °C it hangs `0.214 g × 100² / (8 × 3 670)` = 0.715 m.
/// Under 30 mm of glaze at −2 °C it carries `(0.214 + 900 π 0.030 × 0.04005) g` = 35.41 N/m; `EA` = 4.936 MN, so
/// `EA w² L² / 24` = 2.579e12 N³ and the bracket's constant is 672.5 − 3 670 − 1 619.5 = −4 617 N: `H² (H − 4 617)` =
/// 2.579e12 at 15 438 N, 84 % of its strength, and it hangs 2.87 m.
#[test]
fn an_iced_span_by_hand() {
    let mut span = Overhead::new(Conductor::RABBIT, Meters::new(100.0));
    let (still, mild) = (MetersPerSecond::ZERO, Kelvin::new(288.15).unwrap());
    assert!((span.tension(mild, still).value() - 3_670.0).abs() < 1e-6);
    assert!((span.sag(mild, still).value() - 0.7148).abs() < 1e-3);
    span.glaze = Meters::new(0.030);
    let cold = Kelvin::new(271.15).unwrap();
    let pull = span.tension(cold, still).value();
    assert!((pull / 15_438.0 - 1.0).abs() < 1e-3, "{pull} N");
    assert!((span.sag(cold, still).value() - 2.867).abs() < 5e-3);
}

/// Freezing rain of 5 mm/h on a 10 m/s wind grows Jones's `√(5² + (3.6 × 10 × 0.2613)²) / (0.9 π)` = 3.766 mm an hour, and
/// the span parts within the day; rain that does not freeze leaves it bare.
#[test]
fn an_ice_storm_brings_a_span_down() {
    let bare = Overhead::new(Conductor::RABBIT, Meters::new(100.0));
    let (mut span, storm) = (bare, sample(-2.0, PrecipKind::FreezingRain, 5.0));
    let mut hour = 0;
    while hour < 24 && !span.stand(0, &storm, Amps::ZERO, Seconds::new(3_600.0)) {
        hour += 1;
        assert!((span.glaze.value() - 3.766e-3 * f64::from(hour)).abs() < 2e-5 * f64::from(hour), "{}", span.glaze);
    }
    assert!((6..12).contains(&hour), "parted after {hour} h");
    let mut wet = bare;
    assert!(!wet.stand(0, &sample(2.0, PrecipKind::Rain, 5.0), Amps::ZERO, Seconds::new(3_600.0)));
    assert_eq!(wet, bare);
}

/// 10 mm of glaze at 2 °C in a 10 m/s wind with 100 A through the line: the air brings `π Nu k ΔT` = 14.31 W/m (`Re`
/// 22 540, `Nu` 93.7) and the wire `I² R` = 5.43 W/m, which melts 3.545 g/m in a minute of its 566.9 g/m.
#[test]
fn warm_air_and_the_load_melt_it() {
    let mut span = Overhead { glaze: Meters::new(0.010), ..Overhead::new(Conductor::RABBIT, Meters::new(100.0)) };
    let before = span.ice().value();
    assert!((before - 0.5669).abs() < 1e-4, "{before} kg/m");
    assert!(!span.stand(0, &sample(2.0, PrecipKind::None, 0.0), Amps::new(100.0), Seconds::new(60.0)));
    let melted = before - span.ice().value();
    assert!((melted / 3.545e-3 - 1.0).abs() < 5e-3, "{melted} kg/m");
}
