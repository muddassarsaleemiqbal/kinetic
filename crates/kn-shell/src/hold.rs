//! Holding a lab still: `Space` stops its clock and starts it again, in every lab alike, while the camera still flies.

use bevy::prelude::*;

use crate::OverlayLines;

/// Whether the lab is held.
#[derive(Resource, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Held(pub bool);

/// Runs a lab's stepping only while it is not held.
#[must_use]
pub fn running(held: Res<Held>) -> bool {
    !held.0
}

/// `Space`; the overlay says when the lab is held.
pub(crate) fn toggle(keys: Res<ButtonInput<KeyCode>>, mut held: ResMut<Held>, mut lines: ResMut<OverlayLines>) {
    if !keys.just_pressed(KeyCode::Space) {
        return;
    }
    held.0 = !held.0;
    if held.0 {
        lines.0.insert("held", "held still (Space goes on)".to_owned());
    } else {
        lines.0.remove("held");
    }
}
