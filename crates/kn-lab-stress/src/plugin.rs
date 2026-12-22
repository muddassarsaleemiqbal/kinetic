//! The stress lab's plugin: its scene, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera, hold};

use crate::{look, panel, sim};

/// The stress lab.
pub struct StressLabPlugin;

impl Plugin for StressLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .add_systems(Startup, (camera::spawn, panel::spawn, sim::spawn_light))
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::rebuild,
                    look::draw,
                    sim::step.run_if(hold::running),
                    look::sync,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
