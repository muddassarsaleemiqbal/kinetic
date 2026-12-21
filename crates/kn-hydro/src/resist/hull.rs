//! A hull's principal particulars, the numbers the resistance regressions take, and the water it moves through.

use kn_math::det;
use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, SquareMeters,
};

/// A displacement hull's particulars at its present draft, in the naval architect's usual definitions (Molland,
/// Turnock & Hudson, *Ship Resistance and Propulsion*, 2nd ed., 2017, ch. 3).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hull {
    /// Waterline length `L`.
    pub length: Meters,
    /// Waterline beam `B`.
    pub beam: Meters,
    /// Draft `T`, the deepest point below the surface.
    pub draft: Meters,
    /// Displaced volume `∇`.
    pub volume: CubicMeters,
    /// Wetted surface `S`.
    pub wetted: SquareMeters,
    /// Prismatic coefficient `C_P = ∇ / (A_M L)`.
    pub prismatic: f64,
    /// Midship section coefficient `C_M = A_M / (B T)`.
    pub midship: f64,
    /// Waterplane coefficient `C_WP = A_WP / (L B)`.
    pub waterplane: f64,
    /// Longitudinal centre of buoyancy, per cent of `L` forward of mid-length (negative aft).
    pub centre: f64,
    /// Immersed transom area `A_T` (zero for a hull whose stern leaves the water cleanly).
    pub transom: SquareMeters,
}

impl Hull {
    /// The length Froude number `Fn = V / √(g L)` at `speed`.
    #[must_use]
    pub fn froude(&self, speed: MetersPerSecond, gravity: MetersPerSecondSquared) -> f64 {
        speed.value() / det::sqrt(gravity.value() * self.length.value())
    }
}

/// The water a hull moves through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Water {
    /// Density `ρ` (1025 kg/m³ for sea water at 15 °C, 999 fresh).
    pub density: KilogramsPerCubicMeter,
    /// Dynamic viscosity `μ = ρ ν` (1.22 mPa·s for sea water at 15 °C).
    pub viscosity: PascalSeconds,
    /// Gravity's magnitude.
    pub gravity: MetersPerSecondSquared,
}
