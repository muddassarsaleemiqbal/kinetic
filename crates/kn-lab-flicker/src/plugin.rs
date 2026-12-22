//! The flicker lab's plugin and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, camera};

use crate::{faults, scene};

/// The flicker lab.
pub struct FlickerLabPlugin;

impl Plugin for FlickerLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .init_resource::<scene::Bench>()
            .add_systems(Startup, (camera::spawn, scene::spawn_light))
            .add_systems(FixedUpdate, (scene::step, faults::gap, scene::sync).chain())
            .add_systems(Update, (camera::fly, scene::keys, scene::build, faults::shake).chain());
    }
}
