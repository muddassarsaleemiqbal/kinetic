//! The sun's position (`weather-radiation.md` §1.1): Meeus, *Astronomical Algorithms* (2nd ed., 1998), ch. 25's
//! low-accuracy solar coordinates, ch. 28's equation of time and ch. 16's refraction, as the NOAA solar calculator uses
//! them. Time is the simulation clock, seconds from 2026-01-01 00:00 UTC; the few seconds between Universal and
//! Terrestrial Time are left out (under 0.001° of the sun's place).

use kn_math::det;
use kn_units::{Kelvin, Pascals, Radians, Seconds};

/// The Julian day of the clock's epoch, 2026-01-01 00:00 UTC.
pub const EPOCH: f64 = 2_461_041.5;

/// The Julian day of J2000.0, 2000-01-01 12:00 TT.
const J2000: f64 = 2_451_545.0;

/// Days in a Julian century.
const CENTURY: f64 = 36_525.0;

/// Seconds in a day.
const DAY: f64 = 86_400.0;

/// Below this true altitude, refraction is held at its value here so twilight stays smooth.
const REFRACTION_FLOOR: f64 = -1.0;

/// A place on the ground and its air, which bends the sun's light near the horizon.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    /// Latitude, north positive.
    pub latitude: Radians,
    /// Longitude, east positive.
    pub longitude: Radians,
    /// The air's pressure.
    pub pressure: Pascals,
    /// The air's temperature.
    pub temperature: Kelvin,
}

/// The sun's coordinates on a Julian day.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coordinates {
    /// The apparent ecliptic longitude.
    pub longitude: Radians,
    /// The declination.
    pub declination: Radians,
    /// The equation of time: apparent less mean solar time.
    pub equation_of_time: Seconds,
}

/// The Julian day at a simulation clock.
#[must_use]
pub fn julian_day(clock: Seconds) -> f64 {
    EPOCH + clock.value() / DAY
}

/// The sun's coordinates on Julian day `julian` (Meeus eq. 25.2–25.8, 22.2, 28.3).
#[must_use]
pub fn coordinates(julian: f64) -> Coordinates {
    let t = (julian - J2000) / CENTURY;
    let mean_longitude = (280.466_46 + t * (36_000.769_83 + 0.000_303_2 * t)).rem_euclid(360.0).to_radians();
    let anomaly = (357.529_11 + t * (35_999.050_29 - 0.000_153_7 * t)).to_radians();
    let eccentricity = 0.016_708_634 - t * (0.000_042_037 + 0.000_000_126_7 * t);
    let centre = (1.914_602 - t * (0.004_817 + 0.000_014 * t)) * det::sin(anomaly)
        + (0.019_993 - 0.000_101 * t) * det::sin(2.0 * anomaly)
        + 0.000_289 * det::sin(3.0 * anomaly);
    let node = (125.04 - 1_934.136 * t).to_radians();
    let apparent = mean_longitude + (centre - 0.005_69 - 0.004_78 * det::sin(node)).to_radians();
    let obliquity = (23.439_291 - 0.013_004_2 * t + 0.002_56 * det::cos(node)).to_radians();
    let declination = det::asin(det::sin(obliquity) * det::sin(apparent));
    let y = det::tan(obliquity / 2.0);
    let y = y * y;
    let (l2, l4) = (2.0 * mean_longitude, 4.0 * mean_longitude);
    let e = eccentricity;
    let equation = y * det::sin(l2) - 2.0 * e * det::sin(anomaly) + 4.0 * e * y * det::sin(anomaly) * det::cos(l2)
        - 0.5 * y * y * det::sin(l4)
        - 1.25 * e * e * det::sin(2.0 * anomaly);
    Coordinates {
        longitude: Radians::new(apparent.rem_euclid(core::f64::consts::TAU)),
        declination: Radians::new(declination),
        equation_of_time: Seconds::new(equation / core::f64::consts::TAU * DAY),
    }
}

/// The sun's distance on Julian day `julian`, in its mean one (Meeus eq. 25.5).
#[must_use]
pub fn distance(julian: f64) -> f64 {
    let t = (julian - J2000) / CENTURY;
    let anomaly = (357.529_11 + t * (35_999.050_29 - 0.000_153_7 * t)).to_radians();
    let e = 0.016_708_634 - t * (0.000_042_037 + 0.000_000_126_7 * t);
    // The equation of the centre to its first two terms, in radians.
    let true_anomaly = anomaly + 2.0 * e * det::sin(anomaly) + 1.25 * e * e * det::sin(2.0 * anomaly);
    (1.0 - e * e) / (1.0 + e * det::cos(true_anomaly))
}

/// The true (unrefracted) zenith angle and the azimuth clockwise from north, from latitude, declination and hour angle
/// (Meeus eq. 13.5–13.6).
#[must_use]
pub fn geometric(latitude: Radians, declination: Radians, hour_angle: Radians) -> (Radians, Radians) {
    let (sin_phi, cos_phi) = det::sin_cos(latitude.value());
    let (sin_d, cos_d) = det::sin_cos(declination.value());
    let (sin_h, cos_h) = det::sin_cos(hour_angle.value());
    let cos_zenith = det::clamp(sin_phi * sin_d + cos_phi * cos_d * cos_h, -1.0, 1.0);
    let from_south = det::atan2(sin_h, cos_h * sin_phi - sin_d / cos_d.max(1e-12) * cos_phi);
    let azimuth = (from_south + core::f64::consts::PI).rem_euclid(core::f64::consts::TAU);
    (Radians::new(det::acos(cos_zenith)), Radians::new(azimuth))
}

/// The refraction that lifts the sun at true altitude `altitude` in degrees, in degrees (Sæmundsson's formula, Meeus
/// eq. 16.4, scaled by the air's pressure and temperature as Meeus p. 107 gives).
fn refraction(altitude: f64, place: &Place) -> f64 {
    let h = altitude.max(REFRACTION_FLOOR);
    let minutes = 1.02 / det::tan((h + 10.3 / (h + 5.11)).to_radians());
    minutes / 60.0 * (place.pressure.value() / 101_000.0) * (283.0 / place.temperature.value().max(1.0))
}

/// Where the sun stands seen from a place.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sun {
    /// The apparent zenith angle, refraction included.
    pub zenith: Radians,
    /// The azimuth, clockwise from north.
    pub azimuth: Radians,
    /// The declination.
    pub declination: Radians,
    /// The hour angle: negative in the morning.
    pub hour_angle: Radians,
    /// The Julian day.
    pub julian: f64,
}

impl Sun {
    /// The sun at simulation clock `clock` seen from `place`.
    #[must_use]
    pub fn at(clock: Seconds, place: &Place) -> Self {
        let julian = julian_day(clock);
        let sun = coordinates(julian);
        let universal = (julian - 0.5).rem_euclid(1.0) * DAY;
        let solar = universal + sun.equation_of_time.value() + place.longitude.value() / core::f64::consts::TAU * DAY;
        let hour_angle = (solar / DAY - 0.5) * core::f64::consts::TAU;
        let (true_zenith, azimuth) = geometric(place.latitude, sun.declination, Radians::new(hour_angle));
        let altitude = 90.0 - true_zenith.value().to_degrees();
        let zenith = (90.0 - altitude - refraction(altitude, place)).to_radians();
        Self {
            zenith: Radians::new(zenith),
            azimuth,
            declination: sun.declination,
            hour_angle: Radians::new(hour_angle),
            julian,
        }
    }

    /// The cosine of the zenith angle: negative below the horizon.
    #[must_use]
    pub fn cos_zenith(&self) -> f64 {
        det::cos(self.zenith.value())
    }

    /// The unit vector to the sun in world axes: +x east, +y up, −z north.
    #[must_use]
    pub fn direction(&self) -> [f64; 3] {
        let (sin_z, cos_z) = det::sin_cos(self.zenith.value());
        let (sin_a, cos_a) = det::sin_cos(self.azimuth.value());
        [sin_z * sin_a, cos_z, -sin_z * cos_a]
    }

    /// The day of the year, from 1 on 1 January, with its fraction.
    #[must_use]
    pub fn day_of_year(&self) -> f64 {
        (self.julian - EPOCH).rem_euclid(365.2425) + 1.0
    }
}
