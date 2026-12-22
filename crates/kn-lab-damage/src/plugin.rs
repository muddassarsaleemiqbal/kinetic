//! The damage lab's plugin: its scene, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera, hold};

use crate::{look, panel, sim};

/// The damage lab.
pub struct DamageLabPlugin;

impl Plugin for DamageLabPlugin {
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
                    look::frame,
                    sim::step.run_if(hold::running),
                    look::add,
                    look::sync,
                    look::parts,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
