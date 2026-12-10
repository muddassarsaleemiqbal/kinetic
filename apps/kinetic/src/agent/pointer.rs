//! The mouse, for picking, in an agent run: the window shows the offscreen picture one pixel to one pixel, so a point
//! on the window is the same point on the picture the interface is drawn into. This does what `bevy_picking`'s own
//! mouse input does from the window's events (its `mouse_pick_events`), with the picture as the pointer's target, so
//! buttons hover and press as they would on the window.

use bevy::camera::NormalizedRenderTarget;
use bevy::input::mouse::MouseWheel;
use bevy::picking::pointer::{Location, PointerAction, PointerButton, PointerId, PointerInput};
use bevy::prelude::*;
use bevy::window::{PrimaryWindow, WindowEvent};

use super::screen::Screen;

/// Turns the window's pointer, button and wheel events into the mouse pointer's input on the picture.
pub(super) fn pick(
    mut events: MessageReader<WindowEvent>,
    screen: Res<Screen>,
    window: Query<&Window, With<PrimaryWindow>>,
    mut last: Local<Vec2>,
    mut inputs: MessageWriter<PointerInput>,
) {
    let Ok(window) = window.single() else { return };
    let target = NormalizedRenderTarget::Image(screen.target(window.scale_factor()));
    for event in events.read() {
        let (position, action) = match event {
            WindowEvent::CursorMoved(moved) => {
                let delta = moved.position - *last;
                *last = moved.position;
                (moved.position, PointerAction::Move { delta })
            }
            WindowEvent::MouseButtonInput(input) => {
                let button = match input.button {
                    MouseButton::Left => PointerButton::Primary,
                    MouseButton::Right => PointerButton::Secondary,
                    MouseButton::Middle => PointerButton::Middle,
                    MouseButton::Other(_) | MouseButton::Back | MouseButton::Forward => continue,
                };
                let action = if input.state.is_pressed() {
                    PointerAction::Press(button)
                } else {
                    PointerAction::Release(button)
                };
                (*last, action)
            }
            WindowEvent::MouseWheel(MouseWheel { unit, x, y, phase, .. }) => {
                (*last, PointerAction::Scroll { x: *x, y: *y, unit: *unit, phase: *phase })
            }
            _ => continue,
        };
        inputs.write(PointerInput::new(PointerId::Mouse, Location { target: target.clone(), position }, action));
    }
}
