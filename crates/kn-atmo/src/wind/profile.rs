//! The neutral logarithmic wind profile (Stull, *An Introduction to Boundary Layer Meteorology*, 1988, §9.7.1;
//! EN 1991-1-4:2005 §4.3.2): `s_bl(z) = (z₀ / z₀,ref)^0.07 ln(max(z, 2 z₀) / z₀) / ln(z_ref / z₀,ref)`, the wind at height `z` over
//! roughness `z₀` as a share of the 10 m wind over open country (`z₀,ref` = 0.03 m), held at its 600 m value above the
//! boundary layer. The power is EN 1991-1-4's terrain factor `k_r` (eq. 4.5): rougher ground drags harder on the same wind aloft.
//!
//! - **The sea's roughness** is the wind's own doing ([`sea_roughness`]): Charnock's `0.018 u*² / g` of the waves it raises, and `0.11 ν / u*` where it is too light
//!   to raise any (Smith, "Coefficients for sea surface wind stress", *J. Geophys. Res.* 93, 1988).
//! - **It turns with height** ([`veer`]): friction backs it near the ground, by some 10° over the sea and 20° over rough land from what blows over the boundary layer (§3.1), in the
//!   northern half of the world.

use kn_units::{Meters, MetersPerSecond, Radians};

/// The meteorological reference height, 10 m.
pub const REFERENCE_HEIGHT: f64 = 10.0;
/// The reference terrain's roughness, open country as weather stations stand in, 0.03 m (the "open" class of Davenport's and Wieringa's, *J. Wind Eng. Ind. Aerodyn.* 41, 1992; EN 1991-1-4's own reference,
/// category II, is 0.05 m).
pub const REFERENCE_ROUGHNESS: f64 = 0.03;
/// The top of the boundary layer, where the profile stops growing (§3.1), m.
pub const BOUNDARY_LAYER_TOP: f64 = 600.0;
/// The lowest height the profile is read at (§3.1), m.
const LOWEST: f64 = 0.05;
/// EN 1991-1-4's power of the roughness in its terrain factor.
const TERRAIN: f64 = 0.07;
/// Charnock's constant (§3.1), gravity, m/s², the air's kinematic viscosity, m²/s, and von Kármán's constant.
const CHARNOCK: f64 = 0.018;
const GRAVITY: f64 = 9.806_65;
const AIR: f64 = 1.48e-5;
const KARMAN: f64 = 0.4;
/// How far the wind over the boundary layer is turned from the one at 10 m over a calm sea and over a forest, rad, with those two's roughness, m.
const TURNS: [(f64, f64); 2] = [(0.000_2, 0.174_533), (1.0, 0.349_066)];
/// The smallest roughness taken, m, so the logarithm stays finite.
const SMOOTHEST: f64 = 1e-5;

/// The wind at `z_agl` above ground of roughness `z0`, as a share of the 10 m open-country wind.
#[must_use]
pub fn height_factor(z_agl: Meters, z0: Meters) -> f64 {
    let z0 = kn_math::det::max(z0.value(), SMOOTHEST);
    let z = kn_math::det::clamp(z_agl.value(), LOWEST, BOUNDARY_LAYER_TOP);
    let z = kn_math::det::max(z, 2.0 * z0);
    kn_math::det::pow(z0 / REFERENCE_ROUGHNESS, TERRAIN) * kn_math::det::ln(z / z0)
        / kn_math::det::ln(REFERENCE_HEIGHT / REFERENCE_ROUGHNESS)
}

/// The sea's roughness under a wind that would blow at `speed` 10 m over open country.
#[must_use]
pub fn sea_roughness(speed: MetersPerSecond) -> Meters {
    let speed = kn_math::det::max(speed.value().abs(), 0.1);
    // The waves' roughness hangs on the drag that hangs on the roughness: each round takes the error down by a factor of ten or so.
    let z0 = (0..12).fold(2e-4, |z0, _| {
        let blows = speed * height_factor(Meters::new(REFERENCE_HEIGHT), Meters::new(z0));
        let drags = KARMAN * blows / kn_math::det::ln(REFERENCE_HEIGHT / z0);
        CHARNOCK * drags * drags / GRAVITY + 0.11 * AIR / drags
    });
    Meters::new(z0)
}

/// How far the wind at `z_agl` over roughness `z0` is turned from the one at 10 m, clockwise from above.
#[must_use]
pub fn veer(z_agl: Meters, z0: Meters) -> Radians {
    let [(smooth, least), (rough, most)] = TURNS;
    let ln = |z: f64| kn_math::det::ln(z / smooth);
    let share = ln(kn_math::det::clamp(z0.value(), smooth, rough)) / ln(rough);
    let up = (z_agl.value() - REFERENCE_HEIGHT) / (BOUNDARY_LAYER_TOP - REFERENCE_HEIGHT);
    Radians::new((least + (most - least) * share) * kn_math::det::clamp(up, 0.0, 1.0))
}
