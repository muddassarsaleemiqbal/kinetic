//! The traction lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera, hold};

use crate::{cars, ground, look, panel, props, rails, sim};

/// The traction lab.
pub struct TractionLabPlugin;

impl Plugin for TractionLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .init_resource::<ground::GroundLook>()
            .init_resource::<look::Follow>()
            .add_systems(Startup, ((camera::spawn, look::expose).chain(), panel::spawn, look::spawn_light))
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::drive,
                    sim::rebuild,
                    (cars::draw, rails::draw, props::draw, look::draw).chain(),
                    sim::step.run_if(hold::running),
                    look::sync,
                    props::sync,
                    look::carry,
                    ground::draw,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
