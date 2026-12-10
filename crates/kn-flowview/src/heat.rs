//! The heat overlay's colours.

use bevy::prelude::*;
use kn_shell::draw::f32_of;

/// The heat overlay's colour for a temperature: blue at 20 °C through green and yellow to red at 100 °C.
#[must_use]
pub fn heat_colour(kelvin: f64) -> Color {
    let x = f32_of(((kelvin - 293.15) / 80.0).clamp(0.0, 1.0));
    Color::hsl(240.0 * (1.0 - x), 0.9, 0.5)
}
