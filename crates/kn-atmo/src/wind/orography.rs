//! The terrain's shaping of the wind with no flow solve (§3.3, item 1).
//!
//! - **Crest speedup** over a low hill (Jackson and Hunt, "Turbulent wind flow over a low hill", QJRMS 101, 1975),
//!   in Taylor and Lee's engineering form ("Simple guidelines for estimating wind speed variations due to small-scale
//!   topographic features", Climatological Bulletin 18 (2), 1984): `ΔS = B Φ e^(−A z / L)`, `Φ = H / L` the upwind
//!   slope, `L` the half-length at half height, `B` = 2 and `A` = 3 for a ridge. So
//!   `S = 1 + 2 min(Φ, 0.45) e^(−3 z / L)`.
//! - **Slope updraft** (§3.3): `v_y = |v_h| clamp(φ, ±0.6) e^(−z / 150 m)`, the wind following the ground's slope.
//! - **Lee shelter** behind a rise upwind of the point: the windbreak law of [`windbreak`](super::windbreak) with the
//!   rise as the wall and `η` = 0.25, the floor §3.3 gives; and the air is as much rougher there as in a wall's wake ([`Orography::churns`]).

use kn_units::Meters;

use super::shelter::{windbreak, windbreak_gusts};

/// Taylor and Lee's speedup coefficient for a two-dimensional ridge.
const RIDGE_B: f64 = 2.0;
/// Their decay with height over the half-length, for a ridge.
const RIDGE_A: f64 = 3.0;
/// The steepest upwind slope the speedup takes (§3.3).
const STEEPEST_HILL: f64 = 0.45;
/// The steepest ground slope the updraft follows (§3.3).
const STEEPEST_SLOPE: f64 = 0.6;
/// The height over which the updraft fades (§3.3), m.
const UPDRAFT_DECAY: f64 = 150.0;
/// The wind left in the deepest terrain lee (§3.3).
const LEE_FLOOR: f64 = 0.25;

/// What the caller's terrain probes found along the wind at a point (§3.3).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Orography {
    /// The ground's slope along the wind, `∂y_g / ∂s` (positive climbing into the wind's travel).
    pub slope: f64,
    /// The upwind slope `Φ = H / L` of a convex crest under the point; zero off a crest.
    pub hill: f64,
    /// The crest's half-length `L` at half height.
    pub half_length: Meters,
    /// How far the highest upwind ground within reach rises above the point's ground; zero if none does.
    pub lee_rise: Meters,
    /// How far upwind that rise stands.
    pub lee_distance: Meters,
}

impl Orography {
    /// Flat open ground.
    pub const FLAT: Self =
        Self { slope: 0.0, hill: 0.0, half_length: Meters::ZERO, lee_rise: Meters::ZERO, lee_distance: Meters::ZERO };

    /// The horizontal wind's factor at `z_agl`: the crest's speedup times the lee's shelter.
    #[must_use]
    pub fn factor(&self, z_agl: Meters) -> f64 {
        crest_speedup(z_agl, self.hill, self.half_length) * lee_shelter(self.lee_rise, self.lee_distance, z_agl)
    }

    /// What the lee of the ground upwind adds to the wind's gusts at `z_agl`, over the wind that comes at it ([`windbreak_gusts`]).
    #[must_use]
    pub fn churns(&self, z_agl: Meters) -> f64 {
        if self.lee_rise.value() <= 0.0 {
            return 0.0;
        }
        windbreak_gusts(self.lee_distance, z_agl, self.lee_rise, LEE_FLOOR)
    }
}

/// The crest speedup `1 + 2 min(Φ, 0.45) e^(−3 z / L)` (Taylor and Lee 1984); 1 off a crest.
#[must_use]
pub fn crest_speedup(z_agl: Meters, hill: f64, half_length: Meters) -> f64 {
    let l = half_length.value();
    if hill <= 0.0 || l <= 0.0 {
        return 1.0;
    }
    let decay = kn_math::det::exp(-RIDGE_A * kn_math::det::max(z_agl.value(), 0.0) / l);
    1.0 + RIDGE_B * kn_math::det::min(hill, STEEPEST_HILL) * decay
}

/// The vertical wind a horizontal `speed` makes following ground of `slope` at `z_agl` (§3.3).
#[must_use]
pub fn slope_updraft(speed: f64, slope: f64, z_agl: Meters) -> f64 {
    let fade = kn_math::det::exp(-kn_math::det::max(z_agl.value(), 0.0) / UPDRAFT_DECAY);
    speed * kn_math::det::clamp(slope, -STEEPEST_SLOPE, STEEPEST_SLOPE) * fade
}

/// The shelter behind ground rising `rise` above the point `distance` upwind: the windbreak law with the rise as the
/// wall; 1 where nothing rises.
#[must_use]
pub fn lee_shelter(rise: Meters, distance: Meters, z_agl: Meters) -> f64 {
    if rise.value() <= 0.0 {
        return 1.0;
    }
    windbreak(distance, z_agl, rise, LEE_FLOOR)
}
