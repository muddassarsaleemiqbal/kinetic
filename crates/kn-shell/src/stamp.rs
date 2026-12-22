//! The build stamp, always on screen (plan, R14): the commit, whether it had changes, and when.

use bevy::prelude::*;
use bevy::text::FontSize;

/// Draws the build stamp it is given in the bottom-right corner. The stamp is made by the app's build script, so
/// a commit rebuilds only the app, not this crate or the labs.
pub struct StampPlugin(pub &'static str);

/// The stamp to draw.
#[derive(Resource)]
struct Stamp(&'static str);

impl Plugin for StampPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(Stamp(self.0)).add_systems(Startup, spawn);
    }
}

/// The stamp on the screen, which nothing hides.
#[derive(Component)]
pub(crate) struct Stamped;

fn spawn(mut commands: Commands, stamp: Res<Stamp>) {
    commands.spawn((
        Stamped,
        Text::new(format!("Kinetic {}", stamp.0)),
        TextFont { font_size: FontSize::Px(13.0), ..default() },
        TextColor(Color::srgba(1.0, 1.0, 1.0, 0.7)),
        Node { position_type: PositionType::Absolute, bottom: px(6.0), right: px(8.0), ..default() },
    ));
}
