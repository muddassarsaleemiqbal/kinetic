//! The game's window and Bevy's plugins, as every run starts them.

use bevy::app::PluginGroupBuilder;
use bevy::prelude::*;
use bevy::render::RenderPlugin;
use bevy::render::settings::{RenderCreation, WgpuSettings};
use bevy::window::WindowResolution;

/// The main window, titled with the build stamp.
#[must_use]
pub fn window(stamp: &str) -> Window {
    Window { title: format!("Kinetic {stamp}"), resolution: WindowResolution::new(1280, 720), ..default() }
}

/// Whether the run counts frames instead of the time they take (`--steady`): a lab then does all of a frame's work,
/// however long it takes, so that the same inputs give the same pictures on any machine.
#[derive(Resource, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Steady(pub bool);

/// Bevy's default plugins with `window` as the main window. A silent run never opens the audio device
/// (CLAUDE.md, rule 0). A `steady` run compiles each pipeline before the frame that needs it, so that every run shows
/// a mesh from the same frame on (on macOS Bevy always does).
///
/// A `blind` run draws nothing at all, and does the rest as it always does (`kn-visual-check --mashed`).
#[must_use]
pub fn plugins(window: Window, silent: bool, steady: bool, blind: bool) -> PluginGroupBuilder {
    let mut render = RenderPlugin { synchronous_pipeline_compilation: steady, ..default() };
    if blind {
        render.render_creation = RenderCreation::Automatic(Box::new(WgpuSettings { backends: None, ..default() }));
    }
    let windows = WindowPlugin { primary_window: Some(window), ..default() };
    let plugins = DefaultPlugins.build().set(windows).set(render);
    if silent { plugins.disable::<bevy::audio::AudioPlugin>() } else { plugins }
}
