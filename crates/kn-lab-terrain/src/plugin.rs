//! The terrain lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::camera;

use crate::{follow, ground, look, panel, sim};

/// The terrain lab.
pub struct TerrainLabPlugin;

impl Plugin for TerrainLabPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(sim::Lab::new())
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
                    sim::step,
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
