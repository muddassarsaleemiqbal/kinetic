//! Load and pressure sensitivity of the brush (`tyres.md` §2.5):
//!
//! ```text
//! μ(F_z)      = μ_nom (max(F_z, 0.05 F_z0) / F_z0)^(−λ_μ)                         (Bakker, Nyborg & Pacejka 1987;
//! C_α(F_z, p) = c_α1 F_z0 sin(2 atan(F_z / (c_α2 F_z0))) (1 + q_pα dp)               Gillespie 1992, ch. 10;
//! C_κ(F_z, p) = c_κ0 F_z (1 − c_κ1 df_z) (1 + q_pκ dp)                                Pacejka 2012, §4.3.2)
//! ```
//!
//! with `dp = (p − p₀) / p₀` and `df_z = (F_z − F_z0) / F_z0`. The power law keeps `μ` positive at any overload, so
//! weight transfer lowers an axle's total grip. `C_κ`'s load factor is kept at or above 0.2 of its nominal share so a
//! heavy overload does not make it vanish.

use kn_units::{Meters, Newtons, Pascals};

use crate::brush::Brush;

/// The least share of `C_κ`'s linear load factor kept under heavy overload.
const LEAST_SLIP_SHARE: f64 = 0.2;

/// A tyre's load and pressure laws.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LoadLaw {
    /// The nominal load `F_z0`.
    pub nominal_load: Newtons,
    /// The nominal (placard) gauge pressure `p₀`.
    pub nominal_pressure: Pascals,
    /// The static friction at the nominal load `(μ_x, μ_y)`; a tyre's measured peak is less ([`Brush::peak`]).
    pub friction: [f64; 2],
    /// The friction's fall with load `λ_μ`.
    pub friction_fall: f64,
    /// `(c_α1, c_α2)`: the cornering stiffness over the nominal load per radian, and the load (over the nominal) where
    /// it peaks.
    pub cornering: [f64; 2],
    /// `(c_κ0, c_κ1)`: the slip stiffness over the load, and its fall with load.
    pub slip: [f64; 2],
    /// `(q_pκ, q_pα)`: the stiffnesses' change with pressure.
    pub pressure: [f64; 2],
}

impl LoadLaw {
    fn shares(&self, load: Newtons, pressure: Pascals) -> (f64, f64, f64) {
        let fz0 = self.nominal_load.value();
        let p0 = self.nominal_pressure.value();
        let dfz = if fz0 > 0.0 { (load.value() - fz0) / fz0 } else { 0.0 };
        let dp = if p0 > 0.0 { (pressure.value() - p0) / p0 } else { 0.0 };
        (fz0, dfz, dp)
    }

    /// The static friction `(μ_x, μ_y)` under `load`.
    #[must_use]
    pub fn friction_at(&self, load: Newtons) -> [f64; 2] {
        let fz0 = self.nominal_load.value();
        if fz0.is_nan() || fz0 <= 0.0 {
            return self.friction;
        }
        let r = load.value().max(0.05 * fz0) / fz0;
        let f = libm::pow(r, -self.friction_fall);
        self.friction.map(|m| m * f)
    }

    /// The cornering stiffness `C_α` under `load` at gauge pressure `pressure`.
    #[must_use]
    pub fn cornering_stiffness(&self, load: Newtons, pressure: Pascals) -> Newtons {
        let (fz0, _, dp) = self.shares(load, pressure);
        let [c1, c2] = self.cornering;
        if !(fz0 > 0.0 && c2 > 0.0) {
            return Newtons::new(0.0);
        }
        let fz = load.value().max(0.0);
        let c = c1 * fz0 * libm::sin(2.0 * libm::atan(fz / (c2 * fz0))) * (1.0 + self.pressure[1] * dp);
        Newtons::new(c.max(0.0))
    }

    /// The slip stiffness `C_κ` under `load` at gauge pressure `pressure`.
    #[must_use]
    pub fn slip_stiffness(&self, load: Newtons, pressure: Pascals) -> Newtons {
        let (_, dfz, dp) = self.shares(load, pressure);
        let [c0, c1] = self.slip;
        let share = (1.0 - c1 * dfz).max(LEAST_SLIP_SHARE);
        Newtons::new((c0 * load.value().max(0.0) * share * (1.0 + self.pressure[0] * dp)).max(0.0))
    }

    /// The brush under `load` at `pressure`, its patch `half_length`, its friction scaled by `grip` (the heat, the
    /// wear and the water's multipliers, and the road's own friction against the reference road's).
    #[must_use]
    pub fn brush(&self, load: Newtons, pressure: Pascals, half_length: Meters, grip: f64) -> Brush {
        Brush {
            slip_stiffness: self.slip_stiffness(load, pressure),
            cornering_stiffness: self.cornering_stiffness(load, pressure),
            friction: self.friction_at(load).map(|m| m * grip.max(0.0)),
            half_length,
        }
    }
}
