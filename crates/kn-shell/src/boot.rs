//! The game's window and Bevy's plugins, as every run starts them.

use bevy::app::PluginGroupBuilder;
use bevy::prelude::*;
use bevy::window::WindowResolution;

/// The main window, titled with the build stamp.
#[must_use]
pub fn window(stamp: &str) -> Window {
    Window { title: format!("Kinetic {stamp}"), resolution: WindowResolution::new(1280, 720), ..default() }
}

/// Bevy's default plugins with `window` as the main window. A silent run never opens the audio device
/// (CLAUDE.md, rule 0).
#[must_use]
pub fn plugins(window: Window, silent: bool) -> PluginGroupBuilder {
    let plugins = DefaultPlugins.build().set(WindowPlugin { primary_window: Some(window), ..default() });
    if silent { plugins.disable::<bevy::audio::AudioPlugin>() } else { plugins }
}
