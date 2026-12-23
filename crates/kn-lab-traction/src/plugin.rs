//! The traction lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, Roll, camera, land};

use crate::{cars, ground, haul, look, panel, rails, sim, yard};

/// The traction lab.
pub struct TractionLabPlugin;

impl Plugin for TractionLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<Roll<look::Thing>>()
            .init_resource::<Roll<haul::Piece>>()
            .init_resource::<Roll<yard::Piece>>()
            .init_resource::<look::Follow>()
            .add_systems(Startup, (camera::spawn, panel::spawn, kn_shell::daylight::day))
            .add_systems(
                FixedUpdate,
                (sim::step, look::show, haul::show, yard::show, ground::follow, look::carry).chain(),
            )
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::drive,
                    sim::rebuild,
                    (land::clear, cars::draw, rails::draw, look::frame, look::show, haul::show, yard::show)
                        .chain()
                        .run_if(sim::fresh),
                    rails::follow,
                    look::hold,
                    ground::draw,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
