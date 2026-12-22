//! The air-and-water lab's plugin: its scene, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera, hold};

use crate::{look, panel, props, scenery, sim};

/// The air-and-water lab.
pub struct AirWaterLabPlugin;

impl Plugin for AirWaterLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .init_resource::<scenery::Sea>()
            .add_systems(Startup, (camera::spawn, panel::spawn, sim::spawn_light))
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::check_sea,
                    sim::rebuild,
                    look::draw,
                    props::lay,
                    scenery::lay,
                    sim::step.run_if(hold::running),
                    look::sync,
                    look::follow,
                    props::sync,
                    scenery::waves,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
