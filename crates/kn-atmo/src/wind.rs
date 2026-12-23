//! The mean wind near the ground and its gusts (`air-water-atmosphere.md` §3): the neutral log boundary layer, the
//! terrain's speedup, updraft and lee shelter, windbreak shelter behind walls and buildings, advecting "1 − cos"
//! gust packets and downbursts. `kn-atmo` never reads the terrain: the caller hands in the ground height and the probes it took.
//!
//! The total is `v = v₁₀ s_bl S_terrain S_shelter + v_y,orog + Σ v_gust` (§3); turbulence and wakes add on top.

mod downburst;
mod gust;
mod orography;
mod profile;
mod shelter;

pub use downburst::Downburst;
pub use gust::GustPacket;
pub use orography::{Orography, crest_speedup, lee_shelter, slope_updraft};
pub use profile::{BOUNDARY_LAYER_TOP, REFERENCE_HEIGHT, REFERENCE_ROUGHNESS, height_factor, sea_roughness, veer};
pub use shelter::{ShelterBox, churned, shelter, windbreak, windbreak_gusts};

use kn_math::DVec3;
use kn_units::Meters;

/// The mean wind at a point: the 10 m open-terrain wind `v10` (horizontal) carried to height `z_agl` over roughness
/// `z0`, shaped by the terrain and by `shelter` (0 to 1, from [`shelter`]) and turned with height ([`veer`]), plus the terrain's slope updraft.
#[must_use]
pub fn mean_wind(v10: DVec3, z_agl: Meters, z0: Meters, terrain: &Orography, shelter: f64) -> DVec3 {
    let horizontal = DVec3::new(v10.x, 0.0, v10.z);
    let speed = kn_math::det::hypot(horizontal.x, horizontal.z);
    let scale = height_factor(z_agl, z0) * terrain.factor(z_agl) * kn_math::det::clamp(shelter, 0.0, 1.0);
    let (sin, cos) = kn_math::det::sin_cos(veer(z_agl, z0).value());
    // Clockwise from above: from +x, east, toward +z, south.
    let horizontal = DVec3::new(horizontal.x * cos - horizontal.z * sin, 0.0, horizontal.x * sin + horizontal.z * cos);
    horizontal * scale + DVec3::new(0.0, slope_updraft(speed * scale, terrain.slope, z_agl), 0.0)
}

#[cfg(test)]
mod tests;
