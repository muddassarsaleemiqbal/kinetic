//! What drawing and sound read each frame (`weather.md` §6, phase E): one copy of the sky, the air and the ground at
//! the camera, taken from the world without holding it.

use kn_math::det;
use kn_units::{Meters, Seconds};
use kn_weather_synoptic::Sample;

use crate::ground::Cover;
use crate::world::{Light, WeatherWorld};

/// The weather to draw and hear at one place and moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Snapshot {
    /// When it was taken.
    pub time: Seconds,
    /// The air at the place.
    pub weather: Sample,
    /// The light at the place.
    pub light: Light,
    /// The unit vector to the sun, +x east, +y up, −z north.
    pub sun: [f64; 3],
    /// The unit vector to the moon, the same axes.
    pub moon: [f64; 3],
    /// The water, ice and snow on the ground there.
    pub cover: Cover,
}

impl WeatherWorld {
    /// The snapshot at `time` for a viewer at (`east`, `north`) and `height`.
    #[must_use]
    pub fn snapshot(&self, time: Seconds, east: Meters, north: Meters, height: Meters) -> Option<Snapshot> {
        let weather = self.weather(east, north)?;
        let light = self.light(time, east, north, height)?;
        let moon = {
            let (sin_z, cos_z) = det::sin_cos(light.moon.zenith.value());
            let (sin_a, cos_a) = det::sin_cos(light.moon.azimuth.value());
            [sin_z * sin_a, cos_z, -sin_z * cos_a]
        };
        let cover = self.cover(east, north).unwrap_or_default();
        Some(Snapshot { time, weather, light, sun: light.sun.direction(), moon, cover })
    }
}
