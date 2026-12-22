//! The physics lab's plugin: the lab's world, its camera, menu and HUD, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera};

use crate::{hud, look, menu, sim};

/// The physics lab.
pub struct PhysicsLabPlugin;

impl Plugin for PhysicsLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .add_systems(Startup, (camera::spawn, menu::spawn, hud::spawn, kn_shell::daylight::day))
            .add_systems(FixedUpdate, sim::step)
            .add_systems(
                Update,
                (
                    camera::fly,
                    (menu::buttons, menu::keys, sim::reset).chain(),
                    sim::draw_new,
                    sim::picture,
                    hud::refresh,
                )
                    .chain(),
            );
    }
}
