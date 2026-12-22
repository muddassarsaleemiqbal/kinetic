//! Rain in an electrical box (`weather-precip.md` §4): a site's distribution board with its door off, or shut but proof
//! against less than the rain that is driven at it, lets water run over its terminals, and what they leak to earth trips the
//! residual-current device that guards it.
//!
//! Rain falls at a slant whose tangent is the wind over the drops' fall speed. The drops are those of Marshall and Palmer's
//! sizes (*J. Meteor.* 5, 1948), `Λ = 4.1 R^−0.21` a millimetre with `R` in mm/h, of median volume diameter `3.67 / Λ`; one of
//! `D` mm falls at `9.65 − 10.3 e^(−0.6 D)` m/s (Atlas, Srivastava and Sekhon, *Rev. Geophys.* 11, 1973).

use kn_math::{Complex, det};
use kn_net::ac::Leak;
use kn_net::protection::{Enclosure, Wet};
use kn_net::{Handle, Network};
use kn_units::{Meters, MetersPerSecond, Radians, Seconds, Siemens};

use kn_terrain::Weather;
use kn_weather_synoptic::{Sample, Wind};

/// The slowest a drop falls, m/s: a drizzle's 0.5 mm drop.
const DRIZZLE: f64 = 2.0;

/// A box out in the weather, and its leak on the network.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Board {
    /// The box.
    pub enclosure: Enclosure,
    /// What its live parts leak to earth.
    pub leak: Handle<Leak>,
    /// Which way its lid faces when it does not face up: the compass bearing, clockwise from north.
    pub faces: Radians,
    /// The conductivity of the water in it, S/m: `kn_net_protection`'s [`RAIN`](kn_net::protection::RAIN) on a clean box,
    /// [`RIVER`](kn_net::protection::RIVER) over a site's dirt.
    pub conductivity: f64,
}

/// How fast the drops of rain at `rate` fall.
#[must_use]
pub fn fall_speed(rate: MetersPerSecond) -> MetersPerSecond {
    let hourly = rate.value().max(0.0) * 3.6e6;
    let median = if hourly > 0.0 { 3.67 / 4.1 * det::pow(hourly, 0.21) } else { 0.0 };
    MetersPerSecond::new((9.65 - 10.3 * det::exp(-0.6 * median)).max(DRIZZLE))
}

/// How far from upright rain at `rate` falls in `wind`, towards a face looking to the bearing `faces`: below nothing for one
/// in the lee.
#[must_use]
pub fn slant(rate: MetersPerSecond, wind: &Wind, faces: Radians) -> Radians {
    // Blowing at the face is blowing against the way it looks.
    let (s, c) = det::sin_cos(faces.value());
    let at = -(wind.east.value() * s + wind.north.value() * c);
    Radians::new(det::atan2(at, fall_speed(rate).value()))
}

impl Board {
    /// `dt` passes over it in the weather of `sample`, which rains and dries as `weather` says ([`crate::terrain_weather`]),
    /// with water standing `depth` over its foot: what it leaks is set on `net`.
    pub fn stand(
        &mut self,
        (sample, weather): (&Sample, &Weather),
        depth: Meters,
        dt: Seconds,
        net: &mut Network<Complex>,
    ) -> Siemens {
        let slant = slant(weather.rain, &sample.wind, self.faces);
        self.enclosure.step(&Wet { rain: weather.rain, slant, depth, drying: weather.evaporation }, dt);
        let through = self.enclosure.leak(self.conductivity);
        if let Some(leak) = net.get_mut(self.leak) {
            leak.set(through);
        }
        through
    }
}

#[cfg(test)]
mod tests;
