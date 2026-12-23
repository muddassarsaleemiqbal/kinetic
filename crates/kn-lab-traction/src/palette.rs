//! The lab's colours, picked in sRGB: a surface in full sun shows its own (`kn_shell::daylight`).

use bevy::prelude::*;
use kn_terrain_soil::SoilKind;

/// How a line of the panel or a drawn thing reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Tone {
    /// Plain text.
    Plain,
    /// Within its budget; holding.
    Good,
    /// A note, a transient.
    Busy,
    /// Past its budget; failed.
    Bad,
}

/// A tone's colour on the panel.
pub(crate) const fn text(tone: Tone) -> Color {
    match tone {
        Tone::Plain => Color::srgb(0.95, 0.95, 0.9),
        Tone::Good => Color::srgb(0.45, 0.95, 0.45),
        Tone::Busy => Color::srgb(1.0, 0.78, 0.3),
        Tone::Bad => Color::srgb(1.0, 0.4, 0.35),
    }
}

/// A soil's colour, sRGB: the terrain lab's.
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

/// Bench 7's corner: its frame, its lower and its upper arm, its knuckle, its rack and its tie rod.
pub(crate) const LINKS: [[u8; 3]; 6] =
    [[92, 98, 108], [58, 108, 178], [96, 158, 214], [188, 62, 48], [150, 152, 150], [84, 158, 92]];

/// Bedrock's colour, sRGB.
pub(crate) const ROCK: [f32; 3] = [0.28, 0.28, 0.3];

/// An sRGB colour as the vertex colour the renderer reads: linear RGB, opaque.
pub(crate) fn vertex(srgb: [f32; 3]) -> [f32; 4] {
    let [r, g, b] = srgb;
    Color::srgb(r, g, b).to_linear().to_f32_array()
}

/// A body's colour by its material's density, sRGB as bytes: steel in a machine's yellow, aluminium, concrete, rubber
/// and lighter stuff in grey.
pub(crate) fn body(density: f64) -> [u8; 3] {
    if density > 7000.0 {
        [214, 168, 46]
    } else if density > 2500.0 {
        [190, 196, 204]
    } else if density > 2000.0 {
        [160, 156, 148]
    } else if density > 800.0 {
        [40, 40, 44]
    } else {
        [120, 124, 132]
    }
}
