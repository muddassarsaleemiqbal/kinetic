//! The moon's place, phase and light (`weather-radiation.md` §1.1; plan 1.30). The position is the Astronomical
//! Almanac's low-precision series for the moon's geocentric ecliptic longitude, latitude and horizontal parallax
//! (section D, good to about 0.3°), turned to the horizon through the mean sidereal time (Meeus 1998, eq. 12.4, 13.3,
//! 13.4) and lowered by parallax in altitude. The phase angle follows Meeus eq. 48.2–48.3 and the light Krisciunas &
//! Schaefer (1991, PASP 103, eq. 8, 9 and 20): V = −12.73 + 0.026 |α| + 4e-9 α⁴, I* = 10^(−0.4 (V + 16.57)) foot-
//! candles at the mean distance, dimmed through the air by 0.172 magnitudes an air mass.

use kn_math::det;
use kn_units::{Lux, Radians, Seconds};

use crate::air::air_mass;
use crate::sun::{Place, coordinates, geometric, julian_day};

/// The Julian day of J2000.0.
const J2000: f64 = 2_451_545.0;

/// Days in a Julian century.
const CENTURY: f64 = 36_525.0;

/// The Earth's equatorial radius and the moon's and sun's mean distances, km.
const EARTH_RADIUS: f64 = 6_378.14;
const MOON_DISTANCE: f64 = 384_400.0;
const SUN_DISTANCE: f64 = 149_597_870.7;

/// Lux in a foot-candle.
const FOOT_CANDLE: f64 = 10.763_910_4;

/// The V-band extinction, magnitudes an air mass (Krisciunas & Schaefer 1991).
const EXTINCTION: f64 = 0.172;

/// A sum of `amplitude · sin(phase + rate T)` terms, degrees.
fn series(terms: &[(f64, f64, f64)], t: f64) -> f64 {
    terms.iter().map(|&(a, phase, rate)| a * det::sin((phase + rate * t).to_radians())).sum()
}

/// The moon's geocentric ecliptic longitude and latitude, radians, and its distance, km, on Julian day `julian`.
#[must_use]
pub fn ecliptic(julian: f64) -> (f64, f64, f64) {
    let t = (julian - J2000) / CENTURY;
    let longitude = 218.32
        + 481_267.881 * t
        + series(
            &[
                (6.29, 134.9, 477_198.85),
                (-1.27, 259.2, -413_335.38),
                (0.66, 235.7, 890_534.23),
                (0.21, 269.9, 954_397.70),
                (-0.19, 357.5, 35_999.05),
                (-0.11, 186.6, 966_404.05),
            ],
            t,
        );
    let latitude = series(
        &[(5.13, 93.3, 483_202.03), (0.28, 228.2, 960_400.87), (-0.28, 318.3, 6_003.18), (-0.17, 217.6, -407_332.20)],
        t,
    );
    // The parallax series is in cosines: a quarter turn added to each phase.
    let parallax = 0.950_8
        + series(
            &[
                (0.051_8, 224.9, 477_198.85),
                (0.009_5, 349.2, -413_335.38),
                (0.007_8, 325.7, 890_534.23),
                (0.002_8, 359.9, 954_397.70),
            ],
            t,
        );
    (longitude.to_radians(), latitude.to_radians(), EARTH_RADIUS / det::sin(parallax.to_radians()))
}

/// The moon on the celestial sphere, seen from the Earth's middle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Equatorial {
    /// Its right ascension.
    pub right_ascension: Radians,
    /// Its declination.
    pub declination: Radians,
    /// Its distance, km.
    pub distance: f64,
}

/// The moon on Julian day `julian` (Meeus eq. 13.3 and 13.4).
#[must_use]
pub fn equatorial(julian: f64) -> Equatorial {
    let (longitude, latitude, distance) = ecliptic(julian);
    let t = (julian - J2000) / CENTURY;
    let obliquity = (23.439_291 - 0.013_004_2 * t).to_radians();
    let (sin_l, cos_l) = det::sin_cos(longitude);
    let (sin_b, cos_b) = det::sin_cos(latitude);
    let (sin_e, cos_e) = det::sin_cos(obliquity);
    let right_ascension = det::atan2(sin_l * cos_e - sin_b / cos_b.max(1e-12) * sin_e, cos_l);
    let declination = det::asin(sin_b * cos_e + cos_b * sin_e * sin_l);
    Equatorial { right_ascension: Radians::new(right_ascension), declination: Radians::new(declination), distance }
}

/// The hour angle at `longitude` on Julian day `julian` of what stands at `right_ascension` (Meeus eq. 12.4).
#[must_use]
pub fn hour_angle(julian: f64, longitude: Radians, right_ascension: Radians) -> Radians {
    let days = julian - J2000;
    let t = days / CENTURY;
    let sidereal = (280.460_618_37 + 360.985_647_366_29 * days + 0.000_387_933 * t * t).to_radians();
    Radians::new(sidereal + longitude.value() - right_ascension.value())
}

/// Where the moon stands seen from a place, and how bright it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Moon {
    /// The apparent zenith angle, parallax and refraction included.
    pub zenith: Radians,
    /// The azimuth, clockwise from north.
    pub azimuth: Radians,
    /// The phase angle, sun–moon–Earth: 0 at full moon, π at new.
    pub phase_angle: Radians,
    /// The share of the disc lit, 0 to 1.
    pub illuminated: f64,
    /// Its distance, km.
    pub distance: f64,
    /// The illuminance it gives a level surface under a clear sky.
    pub illuminance: Lux,
}

impl Moon {
    /// The moon at simulation clock `clock` seen from `place`.
    #[must_use]
    pub fn at(clock: Seconds, place: &Place) -> Self {
        let julian = julian_day(clock);
        let (longitude, latitude, _) = ecliptic(julian);
        let cos_b = det::cos(latitude);
        let Equatorial { right_ascension, declination, distance } = equatorial(julian);
        let hour_angle = hour_angle(julian, place.longitude, right_ascension);
        let (true_zenith, azimuth) = geometric(place.latitude, declination, hour_angle);
        let geocentric = 90.0 - true_zenith.value().to_degrees();
        let parallax = det::asin(EARTH_RADIUS / distance).to_degrees() * det::cos(geocentric.to_radians());
        let altitude = geocentric - parallax;
        let zenith = (90.0 - altitude - lift(altitude, place)).to_radians();
        let sun = coordinates(julian).longitude.value();
        let elongation = det::acos(cos_b * det::cos(longitude - sun));
        let phase_angle =
            det::atan2(SUN_DISTANCE * det::sin(elongation), distance - SUN_DISTANCE * det::cos(elongation));
        let illuminated = 0.5 * (1.0 + det::cos(phase_angle));
        let magnitude = brightness(phase_angle.to_degrees(), distance);
        let cos_zenith = det::cos(zenith);
        let clear = air_mass(Radians::new(zenith), place.pressure)
            .map_or(0.0, |mass| magnitude * det::pow(10.0, -0.4 * EXTINCTION * mass) * cos_zenith.max(0.0));
        Self {
            zenith: Radians::new(zenith),
            azimuth,
            phase_angle: Radians::new(phase_angle),
            illuminated,
            distance,
            illuminance: Lux::new(clear),
        }
    }

    /// The cosine of the zenith angle: negative below the horizon.
    #[must_use]
    pub fn cos_zenith(&self) -> f64 {
        det::cos(self.zenith.value())
    }
}

/// The refraction that lifts the moon at true altitude `altitude`, degrees, as for the sun.
fn lift(altitude: f64, place: &Place) -> f64 {
    let h = altitude.max(-1.0);
    let minutes = 1.02 / det::tan((h + 10.3 / (h + 5.11)).to_radians());
    minutes / 60.0 * (place.pressure.value() / 101_000.0) * (283.0 / place.temperature.value().max(1.0))
}

/// The moon's illuminance above the air at phase angle `degrees` and `distance` km, lux, square-law in distance.
#[must_use]
pub fn brightness(degrees: f64, distance: f64) -> f64 {
    let alpha = degrees.abs();
    let magnitude = -12.73 + 0.026 * alpha + 4.0e-9 * alpha * alpha * alpha * alpha;
    let ratio = MOON_DISTANCE / distance.max(1.0);
    FOOT_CANDLE * det::pow(10.0, -0.4 * (magnitude + 16.57)) * ratio * ratio
}

#[cfg(test)]
mod tests;
