//! The machines lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera};

use crate::{look, panel, sim};

/// The machines lab.
pub struct MachinesLabPlugin;

impl Plugin for MachinesLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .add_systems(Startup, ((camera::spawn, sim::expose).chain(), panel::spawn, sim::spawn_light))
            .add_systems(FixedUpdate, (sim::step, look::sync).chain())
            .add_systems(Update, (camera::fly, sim::keys, sim::rebuild, look::draw, panel::refresh).chain());
    }
}
