//! A fan by its dimensionless characteristic and the affinity laws (Eck, *Fans*, 1973, ch. 2; ASHRAE *Handbook, HVAC
//! Systems and Equipment*, 2020, ch. 21): with flow coefficient `φ = Q / (ω D³)`,
//!
//! ```text
//! Δp = ρ (ω D)² ψ(φ),       ψ(φ) = ψ₀ (1 − φ|φ| / φ_max²)
//! P  = ρ ω³ D⁵ λ(φ),        λ(φ) = λ₀ + φ ψ(φ) / η       (φ ψ < 0, the air driving the fan: φ ψ η)
//! ```
//!
//! `ψ₀` is the shutoff pressure, `φ_max` free delivery, `η` the fan's peak efficiency and `λ₀` its windage with no
//! flow. Written out, `Δp = ρ ψ₀ (D² ω|ω| − Q|Q| / (φ_max² D⁴))`, so a stopped fan is the resistance its blades make,
//! and past free delivery (ram air through a slow fan) its pressure rise turns negative and the air drives it. At one
//! `φ`, flow goes as `ω`, pressure as `ω²`, power as `ω³` and torque as `ω²`: halving the speed halves the flow and
//! quarters the torque. The torque is `P ω / (ω² + ω_c²)` with `ω_c` = 1 rad/s, so a stopped fan in a ram flow
//! feels none rather than an unbounded one; above a few rad/s that is `P / ω` to 1e-4.
//!
//! The parabolic `ψ` is the usual single-point fit of a fan curve; a builder's fan data replaces its three numbers.

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, NewtonMeters, Pascals, RadiansPerSecond};

/// The speed below which the torque is eased to zero, rad/s.
const CREEP: f64 = 1.0;

/// A fan.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fan {
    /// Its diameter.
    pub diameter: Meters,
    /// Its pressure coefficient at shutoff, `ψ₀` (on `ρ (ω D)²`).
    pub shutoff: f64,
    /// Its flow coefficient at free delivery, `φ_max` (on `ω D³`).
    pub free_delivery: f64,
    /// Its peak efficiency, `η`.
    pub efficiency: f64,
    /// Its windage power coefficient with no flow, `λ₀` (on `ρ ω³ D⁵`).
    pub windage: f64,
}

impl Fan {
    /// The pressure it adds to `flow` (m³/s through it, forward positive) at `speed`, in air of `density`.
    #[must_use]
    pub fn pressure(&self, density: KilogramsPerCubicMeter, flow: f64, speed: RadiansPerSecond) -> Pascals {
        let (d, w) = (self.diameter.value(), speed.value());
        Pascals::new(density.value() * (self.speed_term() * d * d * w * w.abs() - self.flow_term() * flow * flow.abs()))
    }

    /// The torque its shaft must give it at `flow` and `speed`.
    #[must_use]
    pub fn torque(&self, density: KilogramsPerCubicMeter, flow: f64, speed: RadiansPerSecond) -> NewtonMeters {
        let w = speed.value();
        let air = flow * self.pressure(density, flow, speed).value();
        let eta = det::clamp(self.efficiency, 1e-3, 1.0);
        let moved = if air >= 0.0 { air / eta } else { air * eta };
        let d = self.diameter.value();
        let power = moved + density.value() * det::pow(d, 5.0) * self.windage * w * w * w.abs();
        NewtonMeters::new(power * w / (w * w + CREEP * CREEP))
    }

    /// `ψ₀`, the coefficient of `ρ D² ω|ω|`.
    fn speed_term(&self) -> f64 {
        self.shutoff
    }

    /// `ψ₀ / (φ_max² D⁴)`, the coefficient of `ρ Q|Q|`: the stopped fan's resistance.
    pub(crate) fn flow_term(&self) -> f64 {
        let d2 = self.diameter.value() * self.diameter.value();
        let q = self.free_delivery * d2;
        if q.abs() <= 0.0 { 0.0 } else { self.shutoff / (q * q) }
    }

    /// `ρ ψ₀ D² ω|ω|`, the pressure it makes with no flow.
    pub(crate) fn shut(&self, density: KilogramsPerCubicMeter, speed: RadiansPerSecond) -> f64 {
        let (d, w) = (self.diameter.value(), speed.value());
        density.value() * self.speed_term() * d * d * w * w.abs()
    }
}
