//! The physics lab's plugin: the lab's world, its camera, menu and HUD, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::camera;

use crate::{hud, look, menu, sim};

/// The physics lab.
pub struct PhysicsLabPlugin;

impl Plugin for PhysicsLabPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .add_systems(Startup, (camera::spawn, menu::spawn, hud::spawn, sim::spawn_light))
            .add_systems(
                Update,
                (camera::fly, (menu::buttons, menu::keys, sim::reset).chain(), sim::draw_new, sim::step, hud::refresh)
                    .chain(),
            );
    }
}
