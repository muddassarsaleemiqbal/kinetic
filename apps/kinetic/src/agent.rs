//! The agent player's way in (plan, section 13.3): a local connection that carries only a person's inputs in, and
//! only the screen's picture out. The game draws into a picture of its own, which the window shows and the
//! screenshots are taken from, so a covered window still gives true screenshots (`screen`).
//!
//! Started with `--agent 127.0.0.1:PORT`. Each command becomes the same input message the window system makes from
//! a real keyboard or mouse, written before Bevy's input systems run, so the game cannot tell the agent player from
//! a person.

mod inject;
mod link;
mod pointer;
mod screen;
mod window;

pub(crate) use link::Link;
pub(crate) use window::window;

use bevy::picking::PickingSystems;
use bevy::picking::input::PointerInputSettings;
use bevy::prelude::*;

/// Runs the agent player's connection.
pub(crate) struct AgentPlugin(pub(crate) Link);

impl Plugin for AgentPlugin {
    fn build(&self, app: &mut App) {
        let channel = self.0.listen();
        let screen = screen::Screen::new(&mut app.world_mut().resource_mut::<Assets<Image>>());
        app.insert_resource(channel)
            .insert_resource(screen)
            .init_resource::<inject::Pending>()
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
