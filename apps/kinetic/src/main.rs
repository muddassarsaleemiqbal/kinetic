//! Kinetic: a realistic vehicle building and driving game (plan: `docs/PLAN.md`).

mod agent;
mod labs;
mod overlay;
mod scene;
mod stamp;

use bevy::prelude::*;
use bevy::window::WindowResolution;

fn main() -> AppExit {
    let agent = agent::Link::from_args(std::env::args());
    let lab = labs::Lab::from_args(std::env::args());
    let silent = std::env::var("KINETIC_SILENT").is_ok_and(|v| v == "1");
    let mut window = Window {
        title: format!("Kinetic {}", stamp::STAMP),
        resolution: WindowResolution::new(1280, 720),
        ..default()
    };
    if agent.is_some() {
        // Agent runs stay in the background, on the second display (owner, 2026-12-10).
        window = agent::window(window);
    }
    let mut plugins = DefaultPlugins.build().set(WindowPlugin { primary_window: Some(window), ..default() });
    if silent {
        // Automated runs never open the audio device (CLAUDE.md, rule 0).
        plugins = plugins.disable::<bevy::audio::AudioPlugin>();
    }
    let mut app = App::new();
    app.add_plugins(plugins).add_plugins((stamp::StampPlugin, overlay::OverlayPlugin));
    match lab {
        Some(labs::Lab::Physics) => app.add_plugins(labs::physics::PhysicsLabPlugin),
        Some(labs::Lab::Networks) => app.add_plugins(labs::networks::NetworksLabPlugin),
        None => app.add_plugins(scene::ScenePlugin),
    };
    if let Some(link) = agent {
        app.add_plugins(agent::AgentPlugin(link));
    }
    app.run()
}
