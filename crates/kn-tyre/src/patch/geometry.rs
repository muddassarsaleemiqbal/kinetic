//! The patch's length and the rolling radius from the radial deflection (Pacejka, *Tire and Vehicle Dynamics*,
//! 3rd ed., 2012, §9.2.2 and §2.2; `tyres.md` §2.2):
//!
//! ```text
//! a   = q_a1 · √(max(0, r₀ δ − δ²))        q_a1 = 1.00 radial, 0.92 bias-ply
//! r_e = max(D_r / 2, r₀ − δ / 3)           radial; r₀ − δ / 2 bias-ply
//! ```

use kn_units::Meters;

/// How a tyre's carcass is laid.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Construction {
    /// Radial plies under a belt.
    #[default]
    Radial,
    /// Bias (cross) plies.
    Bias,
}

impl Construction {
    /// The patch-length factor `q_a1`: 1.00 radial, 0.92 bias-ply.
    #[must_use]
    pub const fn length_factor(self) -> f64 {
        match self {
            Self::Radial => 1.0,
            Self::Bias => 0.92,
        }
    }

    /// The share of the deflection the effective rolling radius loses: a third radial, a half bias-ply.
    #[must_use]
    pub const fn rolling_share(self) -> f64 {
        match self {
            Self::Radial => 1.0 / 3.0,
            Self::Bias => 0.5,
        }
    }
}

/// The patch's half-length `a` at radial deflection `deflection` of a tyre of free radius `free`: zero unloaded.
#[must_use]
pub fn half_length(free: Meters, deflection: Meters, construction: Construction) -> Meters {
    let (r, d) = (free.value(), deflection.value().max(0.0));
    Meters::new(construction.length_factor() * libm::sqrt((r * d - d * d).max(0.0)))
}

/// The effective rolling radius `r_e` at deflection `deflection`, never under the rim's radius `rim`.
#[must_use]
pub fn rolling_radius(free: Meters, deflection: Meters, rim: Meters, construction: Construction) -> Meters {
    let r = free.value() - construction.rolling_share() * deflection.value().max(0.0);
    Meters::new(r.max(rim.value()))
}
