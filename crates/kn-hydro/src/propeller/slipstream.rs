//! A screw's slipstream by momentum theory: what a rudder behind it sees (§5.2).
//!
//! An actuator disc of area `A = π D²/4` giving thrust `T` to water arriving at `V_A` speeds it to
//! `V_s = √(V_A² + 2T/(ρ A))` far behind, half of that gain made at the disc, `V_disc = (V_A + V_s)/2`; the jet
//! narrows to keep its flow, to radius `(D/2) √(V_disc / V_s)` (Rankine and Froude's momentum theory; J. Carlton,
//! *Marine Propellers and Propulsion*, 4th ed., 2018). With the boat at rest it is `√(2T/(ρ A))`, the wash that
//! steers a boat with no way on; written so, it holds through `V_A = 0`, where `V_A √(1 + C_T)` would give nothing.
//! The jet is taken fully narrowed at the rudder.

use core::f64::consts::FRAC_PI_4;

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons};

/// A slipstream far behind its screw: its speed and radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slipstream {
    /// The water's speed in it, along the shaft.
    pub speed: MetersPerSecond,
    /// Its radius.
    pub radius: Meters,
}

/// The slipstream of a screw of `diameter` giving `thrust` to water arriving at `advance`, in water of `density`.
/// Thrust astern or no thrust leaves the water as it came.
#[must_use]
pub fn slipstream(
    thrust: Newtons,
    advance: MetersPerSecond,
    diameter: Meters,
    density: KilogramsPerCubicMeter,
) -> Slipstream {
    let (t, va, d) = (thrust.value().max(0.0), advance.value().max(0.0), diameter.value());
    let disc = FRAC_PI_4 * d * d;
    if disc <= 0.0 || density.value() <= 0.0 {
        return Slipstream { speed: MetersPerSecond::new(va), radius: Meters::new(0.5 * d) };
    }
    let vs = det::sqrt(va * va + 2.0 * t / (density.value() * disc));
    let narrowing = if vs > 0.0 { det::sqrt(0.5 * (va + vs) / vs) } else { 1.0 };
    Slipstream { speed: MetersPerSecond::new(vs), radius: Meters::new(0.5 * d * narrowing) }
}
