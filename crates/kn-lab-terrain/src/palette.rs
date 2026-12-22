//! The ground's colours and the light they are seen in.
//!
//! The colours are chosen in sRGB, the space a person picks colours in and the screen shows, and handed to the
//! renderer as linear RGB, the space Bevy reads a mesh's vertex colours in (`Mesh::ATTRIBUTE_COLOR` goes straight
//! into the shader's base colour, unconverted). The camera's exposure is set from the sun's illuminance, so a
//! surface in full sun shows its own colour rather than four times it, washed out to white by the tonemapper
//! (`docs/decisions.md` §267).

use bevy::prelude::*;
use kn_terrain_soil::SoilKind;

#[cfg(test)]
mod tests;

/// The sun's illuminance, lux: a bright day (full sun is about 100,000 lx; Bevy's `light_consts::lux`).
pub(crate) const SUN: f32 = 18_000.0;
/// Where the sun shines from, towards the origin.
pub(crate) const SUN_FROM: Vec3 = Vec3::new(8.0, 14.0, 5.0);
/// Of a white surface's brightness on flat ground in full sun, the sun's share and the ambient light's: together
/// 1.0, so flat ground in sun shows its own colour, and a face turned from the sun still shows a fifth of it.
const KEY: f32 = 0.8;
const FILL: f32 = 0.2;

/// A soil's colour, sRGB: each set apart from the others by hue or lightness (at least 10 in CIE ΔE76, tested).
pub(crate) const fn soil(kind: SoilKind) -> [f32; 3] {
    match kind {
        SoilKind::Sand => [0.89, 0.78, 0.5],
        SoilKind::Loam => [0.42, 0.29, 0.17],
        SoilKind::Clay => [0.72, 0.36, 0.2],
        SoilKind::Gravel => [0.64, 0.63, 0.6],
        SoilKind::Peat => [0.17, 0.12, 0.08],
        SoilKind::Silt => [0.6, 0.62, 0.4],
        SoilKind::Snow => [0.95, 0.96, 0.99],
        SoilKind::CrushedRock => [0.45, 0.48, 0.58],
    }
}

/// The bedrock's colour, sRGB, where the soil has been cut away to it.
pub(crate) const ROCK: [f32; 3] = [0.28, 0.28, 0.3];

/// The wetness ramp's stops, sRGB: dry tan, moist slate, saturated deep blue, at moisture 0, 128 and 255.
const DRY: [f32; 3] = [0.86, 0.74, 0.5];
const DAMP: [f32; 3] = [0.42, 0.52, 0.56];
const WET: [f32; 3] = [0.08, 0.2, 0.56];

/// The colour of ground at `moisture` (saturation × 255), sRGB: dry tan through slate to saturated deep blue, each
/// half of the range blended in sRGB, so its lightness falls evenly from end to end.
pub(crate) fn wetness(moisture: u8) -> [f32; 3] {
    let w = f32::from(moisture) / 255.0;
    if w < 0.5 { mix(DRY, DAMP, 2.0 * w) } else { mix(DAMP, WET, 2.0 * w - 1.0) }
}

/// The colour of ground at `t` of the way from the lowest to the highest drawn, sRGB: dark green to pale.
pub(crate) fn height(t: f32) -> [f32; 3] {
    mix([0.12, 0.22, 0.12], [0.88, 0.9, 0.78], t.clamp(0.0, 1.0))
}

/// The colour of ground that remembers `pressure`, Pa, sRGB: pale where nothing has pressed it past 1 kPa, to deep
/// purple at 1 MPa, even steps for even factors.
pub(crate) fn pressed(pressure: f64) -> [f32; 3] {
    let t = libm::log10((pressure / 1e3).max(1.0)) / 3.0;
    mix([0.93, 0.92, 0.95], [0.29, 0.08, 0.4], kn_shell::draw::f32_of(t.min(1.0)))
}

/// `a` to `b` by `t`.
fn mix(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    [a0 + (b0 - a0) * t, a1 + (b1 - a1) * t, a2 + (b2 - a2) * t]
}

/// An sRGB colour as the vertex colour the renderer reads: linear RGB, opaque.
pub(crate) fn vertex(srgb: [f32; 3]) -> [f32; 4] {
    let [r, g, b] = srgb;
    Color::srgb(r, g, b).to_linear().to_f32_array()
}

/// The sun's cosine on flat ground.
fn sun_on_flat() -> f32 {
    SUN_FROM.normalize_or_zero().y
}

/// The camera's exposure, EV100, at which a white surface on flat ground lit by the sun alone reads [`KEY`]:
/// Bevy's diffuse is `albedo / π · E · cos θ`, scaled by the exposure `2^-EV100 / 1.2` (Filament's physically based
/// camera, which Bevy's `Exposure` follows), so `EV100 = log2(E cos θ / (π · 1.2 · KEY))`.
pub(crate) fn exposure() -> f32 {
    libm::log2f(SUN * sun_on_flat() / (core::f32::consts::PI * 1.2 * KEY))
}

/// The ambient light's brightness at that exposure for a white surface to read [`FILL`] from it alone: Bevy's
/// ambient is `albedo · brightness`, scaled by the same exposure.
pub(crate) fn ambient() -> f32 {
    FILL * 1.2 * libm::exp2f(exposure())
}

/// What a white surface on flat ground in full sun reads before tonemapping, at [`exposure`] with [`ambient`]: the
/// sun's share and the fill's.
#[cfg(test)]
fn white_on_flat() -> f32 {
    let scale = libm::exp2f(-exposure()) / 1.2;
    (SUN * sun_on_flat() / core::f32::consts::PI + ambient()) * scale
}
