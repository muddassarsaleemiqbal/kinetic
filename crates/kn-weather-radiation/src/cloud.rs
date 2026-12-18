//! Sunlight through three cloud layers (`weather-radiation.md` §2.3).

use kn_math::det;
use kn_units::{KilogramsPerSquareMeter, Radians, WattsPerSquareMeter};

use crate::clear::Irradiance;

/// Water's density, kg/m³.
const WATER: f64 = 1_000.0;

/// The cloud droplets' effective radius, 10 µm (Stephens 1978).
const DROPLET: f64 = 10e-6;

/// The slant path's cosine is held at this much near the horizon.
const LOW_SUN: f64 = 0.08;

/// One cloud layer.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CloudLayer {
    /// The share of the sky it covers, 0 to 1.
    pub cover: f64,
    /// Its liquid water path.
    pub water: KilogramsPerSquareMeter,
}

impl CloudLayer {
    /// Its shortwave optical depth, 3/2 · LWP / (ρ_w r_e) (Stephens 1978).
    #[must_use]
    pub fn depth(&self) -> f64 {
        1.5 * self.water.value() / (WATER * DROPLET)
    }
}

/// The total cover of layers that overlap at random: 1 − Π(1 − c_k).
#[must_use]
pub fn cover(layers: &[CloudLayer]) -> f64 {
    1.0 - layers.iter().fold(1.0, |clear, layer| clear * (1.0 - layer.cover.clamp(0.0, 1.0)))
}

/// Clear-sky sunlight `clear` through `layers` at zenith angle `zenith`: the global falls by Kasten & Czeplak's (1980)
/// 1 − 0.75 C^3.4 (never under 8 %), the direct beam by each layer's covered share times its slant transmittance, and
/// what the beam loses the sky gives back as diffuse light.
#[must_use]
pub fn through(clear: Irradiance, zenith: Radians, layers: &[CloudLayer]) -> Irradiance {
    let cos_zenith = det::cos(zenith.value());
    let slant = cos_zenith.max(LOW_SUN);
    let beam = layers.iter().fold(1.0, |kept, layer| {
        let c = layer.cover.clamp(0.0, 1.0);
        kept * ((1.0 - c) + c * det::exp(-layer.depth() / slant))
    });
    let share = (1.0 - 0.75 * det::pow(cover(layers), 3.4)).max(0.08);
    let global = clear.global.value() * share;
    let direct = clear.direct.value() * beam;
    Irradiance {
        global: WattsPerSquareMeter::new(global),
        direct: WattsPerSquareMeter::new(direct),
        diffuse: WattsPerSquareMeter::new((global - direct * cos_zenith.max(0.0)).max(0.0)),
    }
}
