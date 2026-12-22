//! Frost in the ground: how fast it goes down and comes out, and how hard it makes the soil.
//!
//! The frost line follows Stefan's equation ([`super::frost_advance`]) in the soil's own conductivity, frozen on the way down and unfrozen on the way
//! out, by O. Johansen's method (*Thermal Conductivity of Soils*, 1975, CRREL Draft Translation 637; recommended by O. T. Farouki,
//! *Thermal Properties of Soils*, CRREL Monograph 81-1, 1981): between dry and saturated by `Ke`, `S` frozen, `log₁₀ S + 1` unfrozen
//! (`0.7 log₁₀ S + 1` in coarse soil), saturated the geometric mean of its grains and its water or ice. Quartz by texture is C. D.
//! Peters-Lidard and others' ("The effect of soil thermal conductivity parameterization on surface energy fluxes and temperatures",
//! *Journal of the Atmospheric Sciences* 55, 1998, table 2).
//!
//! Its strength is measured: F. H. Sayles, *Creep of Frozen Sands*, CRREL Technical Report 190, 1968, table VI (Manchester fine sand), and Sayles and
//! D. Haines, *Creep of Frozen Silt and Clay*, CRREL Technical Report 252, 1974, table II (Hanover silt, Suffield clay): peak
//! unconfined strength `A θ^b`, `θ` in °F below freezing. They were near saturated; what less ice holds is taken in proportion to the
//! saturation, an estimate.

use kn_units::{Pascals, Radians};

use super::water::SoilWater;
use crate::SoilKind;

/// Conductivities of water, ice, quartz, other minerals and peat's fibre, W/(m·K).
const WATER: f64 = 0.57;
const ICE: f64 = 2.2;
const QUARTZ: f64 = 7.7;
const OTHER: f64 = 2.0;
const FIBRE: f64 = 0.25;
/// Dry peat's, W/(m·K).
const DRY_FIBRE: f64 = 0.05;
/// Grains' density, kg/m³.
const GRAINS: f64 = 2_700.0;
/// Pounds a square inch in pascals.
const PSI: f64 = 6_894.757;

/// The thermal conductivity of `kind` at `saturation`, `frozen` or not, W/(m·K); none for snow.
#[must_use]
pub fn conductivity(kind: SoilKind, saturation: f64, frozen: bool) -> Option<f64> {
    let pores = SoilWater::of(kind)?.porosity;
    let (quartz, coarse) = match kind {
        SoilKind::Loam => (0.6, true),
        SoilKind::Silt | SoilKind::Clay => (0.25, false),
        _ => (0.92, true),
    };
    let density = (1.0 - pores) * GRAINS;
    let (dry, grains) = if kind == SoilKind::Peat {
        (DRY_FIBRE, FIBRE)
    } else {
        let dry = (0.135 * density + 64.7) / (GRAINS - 0.947 * density);
        (dry, libm::pow(QUARTZ, quartz) * libm::pow(OTHER, 1.0 - quartz))
    };
    let full = libm::pow(grains, 1.0 - pores) * libm::pow(if frozen { ICE } else { WATER }, pores);
    let s = saturation.clamp(0.0, 1.0);
    let share = if frozen { s } else { (if coarse { 0.7 } else { 1.0 } * libm::log10(s.max(1e-3)) + 1.0).max(0.0) };
    Some(dry + (full - dry) * share)
}

/// What `kind` at `saturation` holds against being cut or pressed when frozen `chill` K under freezing, over what it holds thawed: the cohesion
/// that with its friction `friction` gives Sayles's strength, `σ = 2 c tan(45° + φ/2)`.
#[must_use]
pub fn frozen_cohesion(kind: SoilKind, saturation: f64, chill: f64, friction: Radians) -> Pascals {
    let (a, b) = match kind {
        SoilKind::Clay => (204.0, 0.43),
        SoilKind::Loam | SoilKind::Silt | SoilKind::Peat => (288.0, 0.55),
        SoilKind::Snow => return Pascals::new(0.0),
        // Manchester sand's 805 psi at 1 °F and 2,790 psi at 17 °F.
        _ => (805.0, 0.439),
    };
    let strength = a * PSI * libm::pow((1.8 * chill).max(0.0), b) * saturation.clamp(0.0, 1.0);
    Pascals::new(0.5 * strength / libm::tan(core::f64::consts::FRAC_PI_4 + 0.5 * friction.value()))
}
