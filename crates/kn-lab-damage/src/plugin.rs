//! The damage lab's plugin: its scene, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, Roll, camera, swept, tip};

use crate::{lens, look, meadow, panel, sim, works};

/// The damage lab.
pub struct DamageLabPlugin;

impl Plugin for DamageLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<Roll<look::Thing>>()
            .init_resource::<Roll<works::Piece>>()
            .init_resource::<look::Skins>()
            .init_resource::<look::Floor>()
            .add_systems(Startup, (camera::spawn, panel::spawn, tip::spawn, kn_shell::daylight::day))
            .add_systems(FixedUpdate, (sim::step, look::show, works::show, meadow::smoke).chain())
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::rebuild,
                    (swept::<works::Piece>, look::frame, look::show, works::show, meadow::smoke)
                        .chain()
                        .run_if(sim::fresh),
                    panel::refresh,
                    lens::point,
                )
                    .chain(),
            );
    }
}
