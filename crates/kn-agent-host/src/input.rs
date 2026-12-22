//! The input messages a real keyboard and mouse make (as `bevy_winit` writes them), for the agent player's commands.

use bevy::input::ButtonState;
use bevy::input::keyboard::{Key, KeyCode, KeyboardInput};
use bevy::input::mouse::{MouseButton, MouseButtonInput, MouseMotion, MouseScrollUnit, MouseWheel};
use bevy::input::touch::TouchPhase;
use bevy::prelude::*;
use bevy::window::{CursorMoved, WindowEvent};
use kn_agent::{Button, Command};

/// The inputs a command writes, as the window system would.
#[derive(bevy::ecs::system::SystemParam)]
pub(super) struct Inputs<'w> {
    keys: MessageWriter<'w, KeyboardInput>,
    buttons: MessageWriter<'w, MouseButtonInput>,
    cursor: MessageWriter<'w, CursorMoved>,
    motion: MessageWriter<'w, MouseMotion>,
    wheel: MessageWriter<'w, MouseWheel>,
    events: MessageWriter<'w, WindowEvent>,
    exit: MessageWriter<'w, AppExit>,
}

impl Inputs<'_> {
    /// Closes the game, as closing its window does.
    pub(super) fn quit(&mut self) {
        self.exit.write(AppExit::Success);
    }
}

/// A pointer, button or wheel input, as the window system writes it. The system's own pointer is never moved, so the
/// person at the Mac keeps theirs.
pub(super) fn mouse(inputs: &mut Inputs, id: Entity, pointer: &mut Option<Vec2>, command: Command) {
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
            turn(inputs, dx, dy);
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

/// The mouse moved by a distance with the pointer captured.
pub(super) fn turn(inputs: &mut Inputs, dx: f32, dy: f32) {
    inputs.motion.write(MouseMotion { delta: Vec2::new(dx, dy) });
}

fn state(down: bool) -> ButtonState {
    if down { ButtonState::Pressed } else { ButtonState::Released }
}

pub(super) fn key(inputs: &mut Inputs, window: Entity, code: &str, down: bool) -> Result<(), String> {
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
