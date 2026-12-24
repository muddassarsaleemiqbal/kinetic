//! The air-and-water lab's plugin: its scene, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use bevy::render::renderer::RenderDevice;
use kn_shell::{LabPlugin, Roll, camera, daylight};

use crate::{look, panel, props, scenery, sim};

/// The air-and-water lab.
pub struct AirWaterLabPlugin;

impl Plugin for AirWaterLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<Roll<look::Thing>>()
            .init_resource::<scenery::Sea>()
            .add_systems(Startup, (camera::spawn, panel::spawn, (daylight::day, sim::storm).chain()))
            .add_systems(FixedUpdate, (sim::step, look::show, look::dust, look::follow, scenery::waves).chain())
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::check_sea.run_if(resource_exists::<RenderDevice>),
                    sim::rebuild,
                    (look::frame, look::show, look::dust).chain().run_if(sim::fresh),
                    props::lay,
                    scenery::lay,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
