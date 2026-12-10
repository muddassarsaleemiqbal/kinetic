//! Where an agent run's window goes (owner, 2026-12-10): in the background, on the second display, so it never
//! disturbs the person at the Mac. The window starts unfocused, so the app is never activated and never comes to
//! the front (bevy_winit skips `activateIgnoringOtherApps` when no window starts focused), and it updates
//! continuously while unfocused, so its screenshots and step times stay those of a running game.

use bevy::prelude::*;
use bevy::window::{Monitor, MonitorSelection, PrimaryMonitor, PrimaryWindow, WindowPosition};

/// The display named by `KINETIC_MONITOR=<index>` (winit's order), when one is.
fn chosen() -> Option<usize> {
    std::env::var("KINETIC_MONITOR").ok()?.parse().ok()
}

/// An agent run's window: unfocused, and hidden until [`place`] has put it on its display (the displays are not
/// known yet when the window is made, so it would open on the main one first).
pub(crate) fn window(base: Window) -> Window {
    Window { focused: false, visible: false, ..base }
}

/// Once the displays are known, centres the window on the one `KINETIC_MONITOR` names, else on the first display
/// that is not the main one (winit's order need not put it second), then shows it. With one display it opens where
/// macOS puts it, still unfocused.
pub(super) fn place(
    mut done: Local<bool>,
    monitors: Query<(Entity, &Monitor, Has<PrimaryMonitor>)>,
    mut windows: Query<&mut Window, With<PrimaryWindow>>,
) {
    if *done || monitors.is_empty() {
        return;
    }
    *done = true;
    let Ok(mut window) = windows.single_mut() else {
        return;
    };
    let target = match chosen() {
        Some(index) => Some(MonitorSelection::Index(index)),
        None => monitors.iter().find(|(_, _, primary)| !primary).map(|(entity, monitor, _)| {
            let name = monitor.name.as_deref().unwrap_or("unnamed");
            info!("agent window: on display {name} at {}", monitor.physical_position);
            MonitorSelection::Entity(entity)
        }),
    };
    match target {
        Some(target) => window.position = WindowPosition::Centered(target),
        None => info!("agent window: one display, left where macOS puts it, unfocused"),
    }
    window.visible = true;
}
