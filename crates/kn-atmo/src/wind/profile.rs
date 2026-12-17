//! The neutral logarithmic wind profile (Stull, *An Introduction to Boundary Layer Meteorology*, 1988, §9.7.1;
//! EN 1991-1-4:2005 §4.3.2): `s_bl(z) = ln(max(z, 2 z₀) / z₀) / ln(z_ref / z₀,ref)`, the wind at height `z` over
//! roughness `z₀` as a share of the 10 m wind over open country (`z₀,ref` = 0.03 m), held at its 600 m value above the
//! boundary layer.

use kn_units::Meters;

/// The meteorological reference height, 10 m.
pub const REFERENCE_HEIGHT: f64 = 10.0;
/// The reference terrain's roughness, open country, 0.03 m (EN 1991-1-4 Table 4.1, category II).
pub const REFERENCE_ROUGHNESS: f64 = 0.03;
/// The top of the boundary layer, where the profile stops growing (§3.1), m.
pub const BOUNDARY_LAYER_TOP: f64 = 600.0;
/// The lowest height the profile is read at (§3.1), m.
const LOWEST: f64 = 0.05;
/// The smallest roughness taken, m, so the logarithm stays finite.
const SMOOTHEST: f64 = 1e-5;

/// The wind at `z_agl` above ground of roughness `z0`, as a share of the 10 m open-country wind.
#[must_use]
pub fn height_factor(z_agl: Meters, z0: Meters) -> f64 {
    let z0 = kn_math::det::max(z0.value(), SMOOTHEST);
    let z = kn_math::det::clamp(z_agl.value(), LOWEST, BOUNDARY_LAYER_TOP);
    let z = kn_math::det::max(z, 2.0 * z0);
    kn_math::det::ln(z / z0) / kn_math::det::ln(REFERENCE_HEIGHT / REFERENCE_ROUGHNESS)
}
