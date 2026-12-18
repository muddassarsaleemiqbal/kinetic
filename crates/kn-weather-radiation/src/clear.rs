//! Clear-sky sunlight (`weather-radiation.md` §2.2): Ineichen & Perez (2002), *Solar Energy* 73(3), 151–157.

use kn_math::det;
use kn_units::{Meters, Radians, WattsPerSquareMeter};

/// Sunlight at a point: global on the horizontal, direct on a surface facing the sun, and diffuse from the sky on the
/// horizontal.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Irradiance {
    /// Global horizontal irradiance.
    pub global: WattsPerSquareMeter,
    /// Direct normal irradiance.
    pub direct: WattsPerSquareMeter,
    /// Diffuse horizontal irradiance.
    pub diffuse: WattsPerSquareMeter,
}

/// The clear-sky sunlight at zenith angle `zenith` through air mass `air_mass` (pressure-corrected), at `elevation`
/// above the sea, under Linke turbidity `linke`, with `above` the sunlight above the air. Dark when there is no air
/// mass (the sun is down).
#[must_use]
pub fn clear_sky(
    zenith: Radians,
    air_mass: Option<f64>,
    elevation: Meters,
    linke: f64,
    above: WattsPerSquareMeter,
) -> Irradiance {
    let Some(m) = air_mass else { return Irradiance::default() };
    let h = elevation.value();
    let (fh1, fh2) = (det::exp(-h / 8_000.0), det::exp(-h / 1_250.0));
    let (cg1, cg2) = (5.09e-5 * h + 0.868, 3.92e-5 * h + 0.038_7);
    let cos_zenith = det::cos(zenith.value()).max(0.0);
    let global = cg1
        * above.value()
        * cos_zenith
        * det::exp(-cg2 * m * (fh1 + fh2 * (linke - 1.0)))
        * det::exp(0.01 * det::pow(m, 1.8));
    let b = 0.664 + 0.163 / fh1;
    let direct = b * above.value() * det::exp(-0.09 * m * (linke - 1.0));
    Irradiance {
        global: WattsPerSquareMeter::new(global),
        direct: WattsPerSquareMeter::new(direct),
        diffuse: WattsPerSquareMeter::new((global - direct * cos_zenith).max(0.0)),
    }
}
