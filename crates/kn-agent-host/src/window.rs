//! Where an agent run's window goes (owner, 2026-12-10): in the background, on the second display, so it never
//! disturbs the person at the Mac. The window starts unfocused, so the app is never activated and never comes to
//! the front (bevy_winit skips `activateIgnoringOtherApps` when no window starts focused), and it updates at 60 frames
//! a second while unfocused or covered, so its screenshots and step times stay those of a running game. It sits below every
//! other window, so it covers nothing; a person sees it by moving the windows above it aside.

use std::time::{Duration, Instant};

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use bevy::window::{Monitor, MonitorSelection, PrimaryMonitor, PrimaryWindow, WindowLevel, WindowPosition};

use super::film::Film;

/// The time a frame of an agent run takes at least: a person's display's 60 a second.
const FRAME: Duration = Duration::from_nanos(16_666_667);

/// The run is on the steady clock throughout (`--steady`).
#[derive(Resource)]
pub(super) struct Steady(pub(super) bool);

/// When the next frame of an agent run may start.
#[derive(Resource, Default)]
pub(super) struct Pace(Option<Instant>);

/// An agent run's frames come at a person's display rate, 60 a second, whether the window is seen, covered or
/// unfocused: the frame waits out what is left of its sixtieth of a second at its end. A covered window is not held
/// to the display's refresh, and its frames ran at some 400 a second, which changed what a script's `wait` of so many
/// frames meant (issue #21). A frame that takes longer starts the next at once, with no catching up.
///
/// The frame waits by yielding its core, not by sleeping (issue #23). On a machine with more runnable threads than
/// cores, a main thread that slept gave its core away, and the frame's next wakeups (the render thread, the pool)
/// each waited for one: frames of 2 ms of work took 30-130 ms. A thread that yields keeps its core and hands it to
/// whichever of the game's threads is ready.
///
/// The game's clock is read here too, as each frame starts, rather than from the render thread's last frame (Bevy's
/// default): with no display to hold the render thread to a steady beat, its instants came unevenly, and a frame
/// after a slow one read a few milliseconds (an overlay showed 342 fps, and the physics lab took no step).
///
/// On the steady clock (`--steady`, or while a film is taken) the game's time moves exactly one sixtieth of a second a
/// frame, whatever the frame took, and with `--steady` nothing is waited for: the same movement then gives the same
/// frames on any machine, as fast as the machine can draw them.
pub(super) fn pace(
    mut next: ResMut<Pace>,
    mut clock: ResMut<TimeUpdateStrategy>,
    steady: Res<Steady>,
    film: Res<Film>,
) {
    if steady.0 || film.rolling() {
        *clock = TimeUpdateStrategy::ManualDuration(FRAME);
        next.0 = None;
        return;
    }
    let now = Instant::now();
    let due = next.0.unwrap_or(now);
    while Instant::now() < due {
        std::thread::yield_now();
    }
    let started = Instant::now();
    next.0 = Some(due.max(now) + FRAME);
    *clock = TimeUpdateStrategy::ManualInstant(started);
}

/// The display named by `KINETIC_MONITOR=<index>` (winit's order), when one is.
fn chosen() -> Option<usize> {
    std::env::var("KINETIC_MONITOR").ok()?.parse().ok()
}

/// An agent run's window: unfocused, below every other window (the game draws into a picture of its own and the
/// screenshots come from it, so a covered window loses nothing), and hidden until [`place`] has put it on its display
/// (the displays are not known yet when the window is made, so it would open on the main one first).
#[must_use]
pub fn window(base: Window) -> Window {
    Window { focused: false, visible: false, window_level: WindowLevel::AlwaysOnBottom, ..base }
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
