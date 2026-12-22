//! What a person out in the day stands in (`weather.md`'s `ComfortEnvironment`, `person-physiology-camera.md` §1.2): its air, its wind, and everything that shines on them, as one mean
//! radiant temperature.
//!
//! They see half sky and half ground: the longwave of each, the sky's scattered light, the ground's thrown back, and the sun's beam on the share of an upright body it falls
//! on, `f_p = 0.308 cos(γ (1 − γ² / 48,402))` with the sun `γ` degrees up (VDI 3787 part 2; K. Blazejczyk and P. Höppe), skin and clothes taking in 0.7 of light and 0.97 of warmth.

use kn_math::det;
use kn_person_physio::thermal::{Medium, Surroundings};
use kn_units::{Kelvin, MetersPerSecond};
use kn_weather_radiation::moist::saturation;

use crate::soak::Day;

const STEFAN: f64 = 5.670_37e-8;
/// The shares of light and of longwave a person takes in, and the ground's emissivity.
const LIGHT: f64 = 0.7;
const WARMTH: f64 = 0.97;
const GROUND: f64 = 0.95;

/// What stands round a person out in `day`, in the sun or, `shaded`, under something that keeps its beam off.
#[must_use]
pub fn outdoors(day: &Day, shaded: bool) -> Surroundings {
    let (air, wind) = day.air;
    let (ground, throws) = day.ground;
    let (_, high) = day.sun;
    let (light, _) = day.sunlight;
    let g = ground.value();
    let longwave = 0.5 * (day.longwave.value() + GROUND * STEFAN * g * g * g * g);
    let scattered = 0.5 * (light.diffuse.value() + throws * light.global.value());
    let up = det::asin(det::clamp(high, 0.0, 1.0)).to_degrees();
    let shows = 0.308 * det::cos((up * (1.0 - up * up / 48_402.0)).to_radians());
    let beam = if shaded || high <= 0.0 { 0.0 } else { shows * light.direct.value() };
    let whole = longwave + LIGHT / WARMTH * (scattered + beam);
    let radiant = Kelvin::new(det::sqrt(det::sqrt(whole / STEFAN))).unwrap_or(air);
    let humidity = det::clamp(day.vapour.value() / saturation(air).value(), 0.0, 1.0);
    let air_speed = MetersPerSecond::new(wind.length().max(0.1));
    Surroundings { medium: Medium::Air, temperature: air, radiant, air_speed, humidity }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_person_physio::{Activity, Physio};
    use kn_units::{Seconds, WattsPerSquareMeter};
    use kn_weather_radiation::{Irradiance, moist::vapour};

    use super::*;

    /// A desert noon: 38 °C and 20 %, 900 W/m² of beam with the sun 70° up, ground at 55 °C throwing back 0.3 of it. By hand 512 W/m² of longwave, `0.72 (½ (100 + 0.3 · 946) + 0.140 · 900)`
    /// = 229 of light, so 65 °C all round against 54 °C where a post keeps the beam off, which a walker's core feels within the hour.
    #[test]
    fn the_sun_is_most_of_the_heat() {
        let k = |c: f64| Kelvin::from_celsius(c).unwrap();
        let w = WattsPerSquareMeter::new;
        let sun = DVec3::new(0.342, 0.940, 0.0);
        let day = Day {
            sun: (sun, sun.y),
            sunlight: (Irradiance { global: w(946.0), direct: w(900.0), diffuse: w(100.0) }, w(1_325.0)),
            longwave: w(400.0),
            air: (k(38.0), DVec3::X * 2.0),
            vapour: vapour(k(38.0), 0.2),
            ground: (k(55.0), 0.3),
        };
        let (open, shade) = (outdoors(&day, false), outdoors(&day, true));
        println!("{:.1} {:.1}", open.radiant.to_celsius(), shade.radiant.to_celsius());
        println!("{:.1} {:.1}", open.wbgt().to_celsius(), shade.wbgt().to_celsius());
        assert!((open.radiant.to_celsius() - 65.0).abs() < 0.5, "{open:?}");
        assert!((shade.radiant.to_celsius() - 54.2).abs() < 0.5, "{shade:?}");
        assert!(open.wbgt().value() > shade.wbgt().value() + 0.5);
        let works = |around: &Surroundings| {
            let mut body = Physio::new(kn_person_body::Build::REFERENCE);
            for _ in 0..3_600 {
                body.step(&Activity::moving(MetersPerSecond::new(1.5)), around, Seconds::new(1.0));
            }
            body.body().core().to_celsius()
        };
        let (hot, less) = (works(&open), works(&shade));
        println!("core {hot:.2} {less:.2}");
        assert!(hot > less + 0.1, "{hot} against {less}");
    }
}
