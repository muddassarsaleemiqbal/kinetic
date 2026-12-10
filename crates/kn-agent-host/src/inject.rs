//! Turns the agent player's commands into the input messages a real keyboard and mouse make (as `bevy_winit` writes
//! them), and saves the screen when asked.

use bevy::input::ButtonState;
use bevy::input::keyboard::{Key, KeyCode, KeyboardInput};
use bevy::input::mouse::{MouseButton, MouseButtonInput, MouseMotion, MouseScrollUnit, MouseWheel};
use bevy::input::touch::TouchPhase;
use bevy::prelude::*;
use bevy::render::view::screenshot::{Screenshot, ScreenshotCaptured, save_to_disk};
use bevy::window::{CursorMoved, PrimaryWindow, WindowEvent};
use kn_agent::{Button, Command, Reply};

use super::link::Channel;
use super::screen::Screen;

/// What the agent player is waiting for.
#[derive(Resource, Default)]
pub(crate) struct Pending {
    frames_left: u32,
    waiting: bool,
    capturing: bool,
    frame: u64,
    /// Where the pointer was last moved to, for the next move's delta.
    pointer: Option<Vec2>,
}

/// The inputs a command writes, as the window system would.
#[derive(bevy::ecs::system::SystemParam)]
pub(crate) struct Inputs<'w> {
    keys: MessageWriter<'w, KeyboardInput>,
    buttons: MessageWriter<'w, MouseButtonInput>,
    cursor: MessageWriter<'w, CursorMoved>,
    motion: MessageWriter<'w, MouseMotion>,
    wheel: MessageWriter<'w, MouseWheel>,
    events: MessageWriter<'w, WindowEvent>,
}

/// One frame of the agent player: finish a wait, or carry out the next command.
pub(crate) fn step(
    mut commands: Commands,
    channel: Res<Channel>,
    screen: Res<Screen>,
    mut pending: ResMut<Pending>,
    mut inputs: Inputs,
    window: Query<Entity, With<PrimaryWindow>>,
    mut exit: MessageWriter<AppExit>,
) {
    pending.frame += 1;
    let frame = pending.frame;
    if pending.capturing {
        return;
    }
    if pending.waiting {
        if pending.frames_left > 0 {
            pending.frames_left -= 1;
            return;
        }
        pending.waiting = false;
        let _ = channel.replies.send(Reply::Done { frame });
    }
    let Some(command) = channel.next() else {
        return;
    };
    let Ok(id) = window.single() else {
        let _ = channel.replies.send(Reply::Refused { reason: "no window".into() });
        return;
    };
    let reply = match command {
        Command::Key { code, down } => key(&mut inputs, id, &code, down).map(|()| Reply::Done { frame }),
        Command::MouseMove { .. }
        | Command::MouseMotion { .. }
        | Command::MouseButton { .. }
        | Command::Wheel { .. } => {
            mouse(&mut inputs, id, &mut pending.pointer, command);
            Ok(Reply::Done { frame })
        }
        Command::Wait { frames } => {
            pending.waiting = true;
            pending.frames_left = frames;
            return;
        }
        Command::Screenshot { path } => {
            pending.capturing = true;
            let replies = channel.replies.clone();
            let mut save = save_to_disk(path.clone());
            // From the offscreen picture, never the window's surface (`screen`).
            commands.spawn(Screenshot::image(screen.0.clone())).observe(
                move |shot: On<ScreenshotCaptured>, mut pending: ResMut<Pending>| {
                    save(shot);
                    pending.capturing = false;
                    let _ = replies.send(Reply::Saved { path: path.clone(), frame: pending.frame });
                },
            );
            return;
        }
        Command::Quit => {
            exit.write(AppExit::Success);
            Ok(Reply::Done { frame })
        }
    };
    let _ = channel.replies.send(reply.unwrap_or_else(|reason| Reply::Refused { reason }));
}

/// A pointer, button or wheel input, as the window system writes it. The system's own pointer is never moved, so the
/// person at the Mac keeps theirs.
fn mouse(inputs: &mut Inputs, id: Entity, pointer: &mut Option<Vec2>, command: Command) {
    match command {
        Command::MouseMove { x, y } => {
            let position = Vec2::new(x, y);
            let delta = pointer.map(|last| position - last);
            *pointer = Some(position);
            let moved = CursorMoved { window: id, position, delta };
            inputs.events.write(WindowEvent::CursorMoved(moved.clone()));
            inputs.cursor.write(moved);
        }
        Command::MouseMotion { dx, dy } => {
            inputs.motion.write(MouseMotion { delta: Vec2::new(dx, dy) });
        }
        Command::MouseButton { button, down } => {
            let button = match button {
                Button::Left => MouseButton::Left,
                Button::Right => MouseButton::Right,
                Button::Middle => MouseButton::Middle,
            };
            let input = MouseButtonInput { button, state: state(down), window: id };
            inputs.events.write(WindowEvent::MouseButtonInput(input));
            inputs.buttons.write(input);
        }
        Command::Wheel { lines } => {
            let wheel =
                MouseWheel { unit: MouseScrollUnit::Line, x: 0.0, y: lines, window: id, phase: TouchPhase::Moved };
            inputs.events.write(WindowEvent::MouseWheel(wheel));
            inputs.wheel.write(wheel);
        }
        _ => {}
    }
}

fn state(down: bool) -> ButtonState {
    if down { ButtonState::Pressed } else { ButtonState::Released }
}

fn key(inputs: &mut Inputs, window: Entity, code: &str, down: bool) -> Result<(), String> {
    let key_code: KeyCode = serde_json::from_value(serde_json::Value::String(code.to_owned()))
        .map_err(|_| format!("no key called {code}"))?;
    let (logical_key, text) = logical(code);
    let input =
        KeyboardInput { key_code, logical_key, state: state(down), text: text.map(Into::into), repeat: false, window };
    inputs.events.write(WindowEvent::KeyboardInput(input.clone()));
    inputs.keys.write(input);
    Ok(())
}

/// The key's meaning on a US layout, as the window system reports it with the physical key.
fn logical(code: &str) -> (Key, Option<String>) {
    let letter = code.strip_prefix("Key").or_else(|| code.strip_prefix("Digit")).filter(|s| s.len() == 1);
    match (letter, code) {
        (Some(c), _) => {
            let c = c.to_lowercase();
            (Key::Character(c.as_str().into()), Some(c))
        }
        (None, "Space") => (Key::Space, Some(" ".to_owned())),
        (None, "Enter") => (Key::Enter, None),
        (None, "Escape") => (Key::Escape, None),
        (None, "Tab") => (Key::Tab, None),
        (None, "Backspace") => (Key::Backspace, None),
        _ => (Key::Unidentified(bevy::input::keyboard::NativeKey::Unidentified), None),
    }
}
