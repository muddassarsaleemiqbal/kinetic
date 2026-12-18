//! The lab's colours and the light they are seen in.
//!
//! Colours are chosen in sRGB and handed to Bevy as such (`Color::srgb`); the camera's exposure is set from the sun's
//! illuminance so a surface in full sun shows its own colour rather than washing out to white (`docs/decisions.md`
//! §267, as the terrain lab does).

use bevy::prelude::*;

#[cfg(test)]
mod tests;

/// The sun's illuminance, lux (the terrain lab's).
pub(crate) const SUN: f32 = 18_000.0;
/// Where the sun shines from, towards the origin.
pub(crate) const SUN_FROM: Vec3 = Vec3::new(8.0, 14.0, 5.0);
/// Of a white surface's brightness on flat ground in full sun, the sun's share and the ambient light's.
const KEY: f32 = 0.8;
const FILL: f32 = 0.2;

/// What a machine on the bench is doing, for its colour and the panel's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Tone {
    /// Plain text; a machine standing still.
    Plain,
    /// Running as it should, or within its budget.
    Good,
    /// The plugs heating, the starter cranking, a set synchronising, a box shifting: a transient under way.
    Busy,
    /// Failed to start, off the bus, or past its budget.
    Bad,
}

/// A tone's colour on the panel, sRGB.
pub(crate) const fn text(tone: Tone) -> [f32; 3] {
    match tone {
        Tone::Plain => [0.95, 0.95, 0.9],
        Tone::Good => [0.45, 0.95, 0.45],
        Tone::Busy => [1.0, 0.78, 0.3],
        Tone::Bad => [1.0, 0.4, 0.35],
    }
}

/// An engine block's colour by its tone, sRGB: a machine's grey at rest, green running, amber busy, red failed.
pub(crate) const fn block(tone: Tone) -> [f32; 3] {
    match tone {
        Tone::Plain => [0.42, 0.44, 0.48],
        Tone::Good => [0.2, 0.62, 0.3],
        Tone::Busy => [0.9, 0.62, 0.12],
        Tone::Bad => [0.78, 0.16, 0.12],
    }
}

/// The flywheel's colour, sRGB: bright steel with a dark mark so its turning shows.
pub(crate) const STEEL: [f32; 3] = [0.72, 0.74, 0.78];
pub(crate) const MARK: [f32; 3] = [0.08, 0.08, 0.1];
/// The bed the machines stand on, sRGB.
pub(crate) const BED: [f32; 3] = [0.3, 0.31, 0.33];

/// An sRGB triple as a colour.
pub(crate) fn colour(srgb: [f32; 3]) -> Color {
    let [r, g, b] = srgb;
    Color::srgb(r, g, b)
}

/// The sun's cosine on flat ground.
fn sun_on_flat() -> f32 {
    SUN_FROM.normalize_or_zero().y
}

/// The camera's exposure, EV100, at which a white surface on flat ground lit by the sun alone reads [`KEY`] (§267:
/// `EV100 = log2(E cos θ / (π · 1.2 · KEY))`).
pub(crate) fn exposure() -> f32 {
    libm::log2f(SUN * sun_on_flat() / (core::f32::consts::PI * 1.2 * KEY))
}

/// The ambient light's brightness at that exposure for a white surface to read [`FILL`] from it alone.
pub(crate) fn ambient() -> f32 {
    FILL * 1.2 * libm::exp2f(exposure())
}

/// What a white surface on flat ground in full sun reads before tonemapping.
#[cfg(test)]
fn white_on_flat() -> f32 {
    let scale = libm::exp2f(-exposure()) / 1.2;
    (SUN * sun_on_flat() / core::f32::consts::PI + ambient()) * scale
}
