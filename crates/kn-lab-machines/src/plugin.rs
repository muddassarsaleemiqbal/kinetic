//! The machines lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera};

use crate::{look, panel, sim, works};

/// The machines lab.
pub struct MachinesLabPlugin;

impl Plugin for MachinesLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .init_resource::<kn_shell::Roll<works::Piece>>()
            .add_systems(Startup, (camera::spawn, panel::spawn, kn_shell::daylight::day))
            .add_systems(FixedUpdate, (sim::step, look::sync, works::show).chain())
            .add_systems(
                Update,
                (camera::fly, sim::keys, sim::rebuild, works::show.run_if(sim::fresh), look::draw, panel::refresh)
                    .chain(),
            );
    }
}
