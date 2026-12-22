//! The person lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera, hold};

use crate::{look, panel, sim, view};

/// The person lab.
pub struct PersonLabPlugin;

impl Plugin for PersonLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::LabRes(sim::Lab::new()))
            .init_resource::<look::Looks>()
            .add_systems(Startup, (camera::spawn, panel::spawn, sim::spawn_light))
            .add_systems(
                Update,
                (
                    sim::keys,
                    camera::fly,
                    sim::rebuild,
                    look::draw,
                    sim::step.run_if(hold::running),
                    look::sync,
                    look::overlay,
                    view::first_person,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
