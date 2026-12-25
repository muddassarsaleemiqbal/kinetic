//! Sunlight on a tilted surface (`weather-radiation.md` §2.4): a solar panel, a roof, a vehicle's skin.

use kn_math::det;
use kn_units::{Radians, WattsPerSquareMeter};

use crate::clear::Irradiance;

/// The beam factor's zenith cosine is held at this much near the horizon (about 85°).
const LOW_SUN: f64 = 0.087;

/// A tilted surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    /// Its tilt from the horizontal.
    pub tilt: Radians,
    /// The cosine of the sun's angle of incidence on it, the dot of its normal and the sun's direction; zero or less
    /// when the sun is behind it.
    pub incidence: f64,
    /// The albedo of the ground in front of it.
    pub albedo: f64,
    /// The share of it the sun's beam reaches, 1 in the open and 0 in shadow.
    pub lit: f64,
}

impl Plane {
    /// The share of the sky it sees, (1 + cos β)/2.
    #[must_use]
    pub fn sky_view(&self) -> f64 {
        0.5 * (1.0 + det::cos(self.tilt.value()))
    }

    /// The direct beam on it.
    fn direct(&self, sky: Irradiance) -> f64 {
        sky.direct.value() * self.incidence.max(0.0) * self.lit.clamp(0.0, 1.0)
    }

    /// The light reflected onto it from the ground.
    fn reflected(&self, sky: Irradiance) -> f64 {
        sky.global.value() * self.albedo * (1.0 - self.sky_view())
    }

    /// The sunlight on it with an isotropic sky (Liu & Jordan; Duffie & Beckman 2013 eq. 2.15.1).
    #[must_use]
    pub fn isotropic(&self, sky: Irradiance) -> WattsPerSquareMeter {
        let diffuse = sky.diffuse.value() * self.sky_view();
        WattsPerSquareMeter::new(self.direct(sky) + diffuse + self.reflected(sky))
    }

    /// The sunlight on it by the Hay–Davies–Klucher–Reindl model (Duffie & Beckman 2013 eq. 2.16.7): the circumsolar
    /// share of the diffuse light follows the beam, into the shade as well, the rest comes from the sky dome with horizon brightening.
    /// `cos_zenith` is the sun's and `above` the sunlight above the air.
    #[must_use]
    pub fn hdkr(&self, sky: Irradiance, cos_zenith: f64, above: WattsPerSquareMeter) -> WattsPerSquareMeter {
        let anisotropy = (sky.direct.value() / above.value().max(1.0)).clamp(0.0, 1.0);
        let beam_factor = self.incidence.max(0.0) / cos_zenith.max(LOW_SUN);
        let modulating = det::sqrt(sky.direct.value() * cos_zenith.max(0.0) / sky.global.value().max(1.0));
        let half = det::sin(0.5 * self.tilt.value());
        let dome = (1.0 - anisotropy) * self.sky_view() * (1.0 + modulating * half * half * half);
        let diffuse = sky.diffuse.value() * (anisotropy * beam_factor * self.lit.clamp(0.0, 1.0) + dome);
        WattsPerSquareMeter::new(self.direct(sky) + diffuse + self.reflected(sky))
    }
}
