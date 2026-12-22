//! Back cavitation on Burrill's diagram (L. C. Burrill, "Developments in propeller design and manufacture for
//! merchant ships", *Transactions of the Institute of Marine Engineers* 55, 1943), read through Carmichael's fit to
//! it as given in MIT OpenCourseWare 2.611, *Marine Power and Propulsion*, Fall 2006, lecture notes on cavitation:
//!
//! - the cavitation number at 0.7 R, `σ = (p_atm + ρ g h − p_v) / (½ ρ (V_A² + (0.7 π n D)²))`, with `h` the shaft's
//!   depth;
//! - the thrust loading `τ_c = T / (A_P ½ ρ V_R²)`, with the projected area `A_P = A_E (1.067 − 0.229 P/D)` (Taylor);
//! - the back-cavitation extent, per cent, `C = (τ_c + 0.3064 − 0.523 σ^0.2) / (0.0305 σ^0.2 − 0.0174)`, fitted for
//!   `C ≤ 25 %` and extrapolated beyond.
//!
//! A screw keeps all its thrust up to [`ONSET`] per cent of back cavitation, Burrill's usual upper limit for a heavily
//! loaded screw; past it the sheet breaks the flow over more of the blade and thrust and torque fall linearly to
//! [`LEAST_KEPT`] at [`BREAKDOWN`] per cent, the design's floor. The shape of that fall is this crate's choice, not a
//! published curve.
//!
//! Burrill's diagram is for blades the water flows along. Blades it meets broadside, on a screw held still or stopping,
//! are stalled, their backs in a wake: what they carry lasts until that wake is at the water's vapour pressure, and is
//! then a cavity's, `C_D (σ) = C_D (0) (1 + σ)` with a flat plate's `C_D (0) = 2π / (4 + π)` (Kirchhoff's free streamlines;
//! C. E. Brennen, *Cavitation and Bubble Dynamics*, 1995, ch. 8).

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Pascals, RadiansPerSecond};

/// Back cavitation, per cent, below which no thrust is lost.
pub const ONSET: f64 = 10.0;
/// Back cavitation, per cent, at which thrust has fallen to [`LEAST_KEPT`].
pub const BREAKDOWN: f64 = 50.0;
/// The least share of thrust and torque a cavitating screw keeps.
pub const LEAST_KEPT: f64 = 0.35;

/// Where a screw runs: its shaft's depth and the pressures on the water.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Immersion {
    /// The shaft centre's depth below the surface (negative above it).
    pub depth: Meters,
    /// The air's pressure on the surface.
    pub atmosphere: Pascals,
    /// The water's vapour pressure (about 1.7 kPa at 15 °C).
    pub vapour: Pascals,
    /// Gravity's magnitude.
    pub gravity: MetersPerSecondSquared,
}

/// The cavitation number at 0.7 R for a screw of `diameter` turning at `shaft` with water arriving at `inflow`.
#[must_use]
pub fn cavitation_number(
    density: KilogramsPerCubicMeter,
    immersion: &Immersion,
    inflow: MetersPerSecond,
    shaft: RadiansPerSecond,
    diameter: Meters,
) -> f64 {
    let rho = density.value();
    let head = immersion.atmosphere.value() + rho * immersion.gravity.value() * det::max(immersion.depth.value(), 0.0)
        - immersion.vapour.value();
    let tip = 0.7 * 0.5 * shaft.value() * diameter.value();
    let dynamic = 0.5 * rho * (inflow.value() * inflow.value() + tip * tip);
    if dynamic <= 0.0 { f64::INFINITY } else { det::max(head, 0.0) / dynamic }
}

/// The back-cavitation extent, per cent, at cavitation number `sigma` and thrust loading `loading`: none at or below
/// zero.
#[must_use]
pub fn back_cavitation(sigma: f64, loading: f64) -> f64 {
    if !sigma.is_finite() {
        return 0.0;
    }
    let root = det::pow(det::max(sigma, 1e-6), 0.2);
    let slope = 0.0305 * root - 0.0174;
    let excess = loading + 0.3064 - 0.523 * root;
    if slope <= 0.0 {
        // At very low σ the fit's lines cross; the screw is fully cavitating.
        return BREAKDOWN;
    }
    det::max(excess / slope, 0.0)
}

/// The share of thrust and torque kept at `cavitation` per cent of back cavitation.
#[must_use]
pub fn thrust_kept(cavitation: f64) -> f64 {
    let fall = det::clamp((cavitation - ONSET) / (BREAKDOWN - ONSET), 0.0, 1.0);
    1.0 - (1.0 - LEAST_KEPT) * fall
}

/// The share of its force a stalled blade keeps at cavitation number `sigma`, loaded to `loading` over its projected
/// area without cavitation.
#[must_use]
pub fn stalled_kept(sigma: f64, loading: f64) -> f64 {
    let plate = core::f64::consts::TAU / (4.0 + core::f64::consts::PI);
    if loading <= 0.0 { 1.0 } else { det::min(plate * (1.0 + sigma) / loading, 1.0) }
}
