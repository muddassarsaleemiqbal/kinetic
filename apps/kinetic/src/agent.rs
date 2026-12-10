//! The agent player's way in (plan, section 13.3): a local connection that carries only a person's inputs in, and
//! only the screen's picture out.
//!
//! Started with `--agent 127.0.0.1:PORT`. Each command becomes the same input message the window system makes from
//! a real keyboard or mouse, written before Bevy's input systems run, so the game cannot tell the agent player from
//! a person.

mod inject;
mod link;
mod window;

pub(crate) use link::Link;
pub(crate) use window::window;

use bevy::prelude::*;

/// Runs the agent player's connection.
pub(crate) struct AgentPlugin(pub(crate) Link);

impl Plugin for AgentPlugin {
    fn build(&self, app: &mut App) {
        let channel = self.0.listen();
        app.insert_resource(channel)
            .init_resource::<inject::Pending>()
            .insert_resource(bevy::winit::WinitSettings::continuous())
            .add_systems(PreUpdate, inject::step.before(bevy::input::InputSystems))
            .add_systems(Update, window::place);
    }
}
