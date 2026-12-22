//! The lab's colours, picked in sRGB: a surface in full sun shows its own (`kn_shell::daylight`).

use bevy::prelude::*;

#[cfg(test)]
mod tests;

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
