//! The person lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, Roll, camera};

use crate::{look, panel, people, sim, view};

/// The person lab.
pub struct PersonLabPlugin;

impl Plugin for PersonLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::LabRes(sim::Lab::new()))
            .init_resource::<Roll<look::Thing>>()
            .init_resource::<look::Marks>()
            .init_resource::<people::People>()
            .init_resource::<view::Own>()
            .add_systems(Startup, (camera::spawn, panel::spawn, kn_shell::daylight::day))
            .add_systems(
                FixedUpdate,
                (people::watch, sim::step, look::show, look::prints, look::mark, view::first_person).chain(),
            )
            .add_systems(
                Update,
                (
                    sim::keys,
                    camera::fly,
                    sim::rebuild,
                    (look::frame, look::show, look::rivers).chain().run_if(sim::fresh),
                    // Asked for or let go while the lab is held, it is seen at once.
                    view::first_person.run_if(view::turned),
                    look::overlay,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}
