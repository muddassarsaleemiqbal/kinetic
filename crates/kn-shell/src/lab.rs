//! What every lab has: a stage its things are placed on, the flying camera's transform, and `Space` to hold it.

use bevy::input::InputSystems;
use bevy::prelude::*;
use bevy::transform::TransformSystems;

use crate::{boot, hold, stage};

/// The labs' shared part; each lab's plugin adds it.
pub struct LabPlugin;

impl Plugin for LabPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<stage::Stage>()
            .init_resource::<hold::Held>()
            .init_resource::<boot::Steady>()
            .add_systems(PreUpdate, (hold::toggle.after(InputSystems), stage::settle))
            .add_systems(PostUpdate, stage::place.before(TransformSystems::Propagate));
    }
}
