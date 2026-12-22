//! The networks lab's plugin: the flow view, the benches, the camera, HUD and hover readings, and the order its
//! systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera, hold, tip};

use crate::{bench, flow, hover, hud, legend, look};

/// The networks lab.
pub struct NetworksLabPlugin;

impl Plugin for NetworksLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((LabPlugin, kn_flowview::FlowViewPlugin))
            .insert_resource(bench::Lab::new())
            .add_systems(Startup, (look::spawn_camera, hud::spawn, tip::spawn, look::spawn_light))
            .add_systems(
                Update,
                (
                    camera::fly,
                    hud::keys,
                    bench::reset,
                    look::respawn,
                    bench::step.run_if(hold::running),
                    look::draw,
                    flow::draw,
                    hover::read,
                    legend::place,
                    hud::refresh,
                )
                    .chain(),
            );
    }
}
