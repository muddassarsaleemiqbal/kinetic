//! The agent player's plugin: the link, the offscreen picture, the injected input and the pacing, each in its
//! place in Bevy's frame.

use bevy::picking::PickingSystems;
use bevy::picking::input::PointerInputSettings;
use bevy::prelude::*;

use crate::{Link, film, inject, pointer, screen, window};

/// Runs the agent player's connection.
pub struct AgentPlugin(pub Link);

impl Plugin for AgentPlugin {
    fn build(&self, app: &mut App) {
        let channel = self.0.listen();
        let screen = screen::Screen::new(&mut app.world_mut().resource_mut::<Assets<Image>>());
        app.insert_resource(channel)
            .insert_resource(screen)
            .init_resource::<inject::Pending>()
            .init_resource::<film::Film>()
            .insert_resource(window::Steady(self.0.steady()))
            .insert_resource(bevy::winit::WinitSettings::continuous())
            .init_resource::<window::Pace>()
            // The mouse picks on the offscreen picture the window shows, not on the window (`pointer`).
            .insert_resource(PointerInputSettings { is_mouse_enabled: false, is_touch_enabled: true })
            .add_systems(Startup, screen::spawn)
            .add_systems(First, (screen::fit, pointer::pick.in_set(PickingSystems::Input)))
            .add_systems(PreUpdate, inject::step.before(bevy::input::InputSystems))
            .add_systems(Update, window::place)
            .add_systems(Last, window::pace);
    }
}
