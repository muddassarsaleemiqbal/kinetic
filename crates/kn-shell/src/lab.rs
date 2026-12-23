//! What every lab has: a stage its things are placed on, beats its world goes on in, the flying camera's transform, and
//! `Space`, `,` and `.` to hold and slow it.

use bevy::input::InputSystems;
use bevy::prelude::*;
use bevy::time::TimeSystems;
use bevy::transform::TransformSystems;

use crate::{beat, boot, cast, daylight, haze, hold, land, stage};

/// The labs' shared part; each lab's plugin adds it.
pub struct LabPlugin;

impl Plugin for LabPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<stage::Stage>()
            .init_resource::<boot::Steady>()
            .init_resource::<beat::Moment>()
            .init_resource::<beat::Pace>()
            .init_resource::<cast::Made>()
            .init_resource::<land::Lands>()
            .init_resource::<haze::Haze>()
            .insert_resource(Time::<Fixed>::from_duration(beat::BEAT))
            .add_systems(Startup, haze::spawn.run_if(haze::drawn))
            .add_systems(First, beat::allow.before(TimeSystems))
            .add_systems(PreUpdate, (hold::toggle.after(InputSystems), stage::settle))
            .add_systems(FixedFirst, beat::begin)
            .add_systems(FixedLast, beat::end)
            .add_systems(Update, (daylight::shade, daylight::clear))
            .add_systems(
                PostUpdate,
                (beat::stand, stage::place, haze::draw.run_if(haze::drawn)).chain().before(TransformSystems::Propagate),
            )
            .add_systems(PostUpdate, cast::fade);
    }
}
