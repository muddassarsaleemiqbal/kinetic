//! The terrain lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, Roll, camera, land, swept, tip};

use crate::{arrows, chart, dials, follow, ground, hover, laser, levers, loader, look, panel, pumps, sim};

/// The terrain lab.
pub struct TerrainLabPlugin;

impl Plugin for TerrainLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<Roll<look::Thing>>()
            .init_resource::<ground::GroundLook>()
            .init_resource::<follow::Follow>()
            .init_resource::<Roll<pumps::Piece>>()
            .init_resource::<Roll<laser::Piece>>()
            .init_resource::<Roll<loader::Piece>>()
            .init_resource::<chart::Chart>()
            .init_resource::<arrows::Arrows>()
            .add_systems(
                Startup,
                (camera::spawn, panel::spawn, chart::spawn, tip::spawn, arrows::over, kn_shell::daylight::day),
            )
            .add_systems(
                FixedUpdate,
                (
                    sim::step,
                    look::show,
                    pumps::show,
                    laser::show,
                    loader::show,
                    look::dust,
                    ground::follow,
                    follow::carry,
                )
                    .chain(),
            )
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    levers::pull,
                    dials::turn,
                    sim::rebuild,
                    (
                        (land::clear, swept::<pumps::Piece>, swept::<laser::Piece>, swept::<loader::Piece>),
                        look::frame,
                        look::show,
                        (pumps::show, laser::show, loader::show).chain(),
                        look::dust,
                    )
                        .chain()
                        .run_if(sim::fresh),
                    follow::pick,
                    follow::focus,
                    ground::shade,
                    ground::draw,
                    panel::refresh,
                    chart::refresh,
                    (hover::read, arrows::draw),
                )
                    .chain(),
            );
    }
}
