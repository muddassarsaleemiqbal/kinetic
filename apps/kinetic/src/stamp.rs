//! The build stamp, always on screen (plan, R14): the commit, whether it had changes, and when.

use bevy::prelude::*;
use bevy::text::FontSize;

/// The build this binary was made from.
pub(crate) const STAMP: &str = env!("KINETIC_STAMP");

/// Draws the stamp in the bottom-right corner.
pub(crate) struct StampPlugin;

impl Plugin for StampPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, spawn);
    }
}

fn spawn(mut commands: Commands) {
    commands.spawn((
        Text::new(format!("Kinetic {STAMP}")),
        TextFont { font_size: FontSize::Px(13.0), ..default() },
        TextColor(Color::srgba(1.0, 1.0, 1.0, 0.7)),
        Node { position_type: PositionType::Absolute, bottom: px(6.0), right: px(8.0), ..default() },
    ));
}
