//! A rough hull. Paint, slime, weed and barnacles stand up out of the water's thin film along the plating and raise its friction, as much as
//! grains of sand of a height `k_s` would.
//!
//! Past the height where the film no longer covers it a plate `L` long has friction by its roughness alone, `C_F = (1.89 + 1.62 log₁₀(L/k_s))^(−2.5)`
//! (H. Schlichting, *Boundary-Layer Theory*, 7th ed., 1979, ch. 21), and the allowance is what that is above the smooth line's. `k_s` by what grows on
//! the hull is M. P. Schultz's ("Effects of coating roughness and biofouling on ship resistance and powering", *Biofouling* 23, 2007, table 1).

use kn_math::det;
use kn_units::{Meters, MetersPerSecond};

use super::{Hull, Water, friction_line};

/// What a hull's bottom is like.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Fouling {
    /// As smooth as a tow tank's model.
    #[default]
    Smooth,
    /// Fresh antifouling paint.
    Painted,
    /// Old paint, or a light slime.
    Slime,
    /// A heavy slime.
    HeavySlime,
    /// Weed, or small barnacles.
    Weed,
    /// Barnacles.
    Barnacles,
    /// Barnacles thick all over.
    Crusted,
}

impl Fouling {
    /// The height of sand that drags as it does, `k_s`.
    #[must_use]
    pub const fn sand(self) -> Meters {
        Meters::new(match self {
            Self::Smooth => 0.0,
            Self::Painted => 30e-6,
            Self::Slime => 100e-6,
            Self::HeavySlime => 300e-6,
            Self::Weed => 1e-3,
            Self::Barnacles => 3e-3,
            Self::Crusted => 10e-3,
        })
    }
}

/// The roughness allowance `ΔC_F` of `hull` at `speed` through `water` with its bottom as rough as sand of height `sand`.
#[must_use]
pub fn allowance(hull: &Hull, water: &Water, speed: MetersPerSecond, sand: Meters) -> f64 {
    let (l, k) = (hull.length.value(), sand.value());
    if l <= 0.0 || k <= 0.0 {
        return 0.0;
    }
    let reynolds = water.density.value() * speed.value().abs() * l / water.viscosity.value();
    let rough = det::pow(1.89 + 1.62 * det::log10(det::max(l / k, 10.0)), -2.5);
    det::max(rough - friction_line(reynolds), 0.0)
}
