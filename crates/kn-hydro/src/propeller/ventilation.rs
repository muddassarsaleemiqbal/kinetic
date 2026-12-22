//! Ventilation: a screw near the surface makes waves, loses the part of its disc that is out of the water and draws air
//! down, and grips with what is left.
//!
//! With its shaft `h` deep and radius `R` it keeps (K. J. Minsaas, O. M. Faltinsen and B. Persson, "On the importance of
//! added resistance, propeller immersion and propeller ventilation for large ships in a seaway", PRADS, 1983)
//!
//! `β = 1 − 0.675 (1 − 0.769 h/R)^1.258`, `h/R < 1.3`,
//!
//! of its thrust: the dry share of its disc, the waves it makes and each blade's lift growing back after it dips
//! (Wagner), together. Half out of the water it keeps a third, not a half.
//!
//! Turned hard with little way on it also sucks air down from the surface, and its blades then run in it: their lift is a
//! flat plate's with its back at the air's pressure, `C_L = π α/2 + 2 g h/V²`, giving `K_T = 1.5 (A_E/A_0) C_L` (Minsaas and
//! others 1983, as A. M. Kozlowska and others give it, "Time domain modeling of propeller forces due to ventilation in static and
//! dynamic conditions", *Journal of Marine Science and Engineering* 8, 2020). In solid water the same blades at the same angle to
//! the water have `2π α`, four times the first part, so a screw run dry of water on its backs keeps a quarter and what its depth
//! adds. They measure the surface's air reaching the blades from `h/R` 1.2 up, whole on a screw at bollard, and hardly on one
//! with way on. How it comes in between is this crate's estimate: in a straight line from none of the blades' area at `h/R` 1.2 to all
//! of it at nothing, and gone by an advance ratio of 0.5.
//!
//! Torque keeps `β^m`: `m` 0.85 for an open screw, 0.8 for one in a duct (the same).

use kn_math::det;
use kn_units::{Meters, MetersPerSecondSquared};

/// The immersion over the radius from which the surface takes nothing.
const CLEAR: f64 = 1.3;
/// The immersion over the radius the surface's air reaches down to.
const REACHED: f64 = 1.2;
/// The advance ratio by which it draws no air down.
const WAY: f64 = 0.5;

/// A screw working near the surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Working {
    /// Its shaft's depth below the surface, negative above it.
    pub depth: Meters,
    /// Its diameter.
    pub diameter: Meters,
    /// Its expanded blade area over its disc's.
    pub area_ratio: f64,
    /// Its advance ratio.
    pub advance: f64,
    /// Its blades' thrust coefficient there in solid water.
    pub thrust: f64,
    /// Its blades' speed over the water at 0.7 of its radius, squared, m²/s².
    pub speed2: f64,
}

/// The share of its thrust a screw keeps with its shaft `depth` deep, by the surface's waves and what of it is dry.
#[must_use]
pub fn near_surface(depth: Meters, diameter: Meters) -> f64 {
    let ratio = 2.0 * depth.value() / det::max(diameter.value(), 1e-9);
    if ratio >= CLEAR {
        return 1.0;
    }
    det::max(1.0 - 0.675 * det::pow(det::max(1.0 - 0.769 * ratio, 0.0), 1.258), 0.0)
}

/// The share of its thrust `at` keeps between the waves and the air it draws down, under `gravity`.
#[must_use]
pub fn kept_near(at: &Working, gravity: MetersPerSecondSquared) -> f64 {
    let whole = near_surface(at.depth, at.diameter);
    let ratio = 2.0 * at.depth.value() / det::max(at.diameter.value(), 1e-9);
    let drawn = det::clamp(1.0 - ratio / REACHED, 0.0, 1.0) * det::clamp(1.0 - at.advance.abs() / WAY, 0.0, 1.0);
    if whole <= 0.0 || drawn <= 0.0 || at.thrust <= 0.0 || at.speed2 <= 0.0 {
        return whole;
    }
    let head = 2.0 * gravity.value() * det::max(at.depth.value(), 0.0) / at.speed2;
    let aired = det::min(0.25 + 1.5 * at.area_ratio * head / at.thrust, 1.0);
    whole * (1.0 - drawn * (1.0 - aired))
}
