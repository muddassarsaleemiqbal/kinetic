//! The traction lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, Roll, camera};

use crate::{cars, ground, look, panel, rails, sim};

/// The traction lab.
pub struct TractionLabPlugin;

impl Plugin for TractionLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<Roll<look::Thing>>()
            .init_resource::<ground::GroundLook>()
            .init_resource::<look::Follow>()
            .add_systems(Startup, ((camera::spawn, look::expose).chain(), panel::spawn, look::spawn_light))
            .add_systems(FixedUpdate, (sim::step, look::show, look::carry).chain())
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::drive,
                    sim::rebuild,
                    (cars::draw, rails::draw, look::frame, look::show).chain().run_if(sim::fresh),
                    look::hold,
                    ground::draw,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
