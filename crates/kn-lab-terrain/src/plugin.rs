//! The terrain lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera, hold};

use crate::{follow, ground, look, panel, sim};

/// The terrain lab.
pub struct TerrainLabPlugin;

impl Plugin for TerrainLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .init_resource::<ground::GroundLook>()
            .init_resource::<follow::Follow>()
            .add_systems(Startup, ((camera::spawn, sim::expose).chain(), panel::spawn, sim::spawn_light))
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::rebuild,
                    look::draw,
                    sim::step.run_if(hold::running),
                    look::sync,
                    follow::carry,
                    ground::draw,
                    ground::parcels,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
