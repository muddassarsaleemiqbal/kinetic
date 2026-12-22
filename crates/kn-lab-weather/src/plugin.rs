//! The weather lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera};

use crate::{map, marks, panel, plot, sim, sky};

/// The weather lab.
pub struct WeatherLabPlugin;

impl Plugin for WeatherLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<map::MapLook>()
            .add_systems(Startup, ((camera::spawn, sim::aim).chain(), panel::spawn, sim::spawn_light, sky::spawn))
            .add_systems(FixedUpdate, sim::step)
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::rebuild,
                    sim::strike,
                    map::draw,
                    marks::gauges,
                    marks::lines,
                    plot::draw,
                    sky::follow,
                    marks::flashes,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
