//! Holding a lab still: `Space` stops its clock and starts it again, in every lab alike, while the camera still flies.

use bevy::prelude::*;

use crate::OverlayLines;

/// `Space`; the overlay says when the lab is held. No beat is due while the clock stands ([`crate::beat`]).
pub(crate) fn toggle(
    keys: Res<ButtonInput<KeyCode>>,
    mut time: ResMut<Time<Virtual>>,
    mut lines: ResMut<OverlayLines>,
) {
    if !keys.just_pressed(KeyCode::Space) {
        return;
    }
    if time.is_paused() {
        time.unpause();
        lines.0.remove("held");
    } else {
        time.pause();
        lines.0.insert("held", "held still (Space goes on)".to_owned());
    }
}
