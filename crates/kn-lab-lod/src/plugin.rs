//! The lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::land::{self, Lands};
use kn_shell::{LabPlugin, Roll, camera};

use crate::{look, panel, sim};

/// The level of detail lab.
pub struct LodLabPlugin;

impl Plugin for LodLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<look::Tint>()
            .init_resource::<Roll<look::Mark>>()
            .init_resource::<Lands>()
            .add_systems(Startup, (camera::spawn, kn_shell::daylight::day, panel::spawn))
            .add_systems(FixedUpdate, (sim::step, look::follow, look::show, look::ground).chain())
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    land::clear.run_if(sim::asked),
                    sim::rebuild,
                    look::tint,
                    look::frame.run_if(sim::fresh),
                    look::show.run_if(look::stale),
                    look::ground.run_if(look::stale),
                    look::arcs,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
