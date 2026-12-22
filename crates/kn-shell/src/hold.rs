//! A lab's clock, in every lab alike, while the camera still flies: `Space` stops it and starts it again, `,` slows it by
//! half and `.` brings it back, and while it is stopped `.` lets one beat go by. It is the world that goes slower, never
//! the picture alone (`PLAN.md` §14.2): each beat is still four of the solver's steps, only fewer of them a second.

use bevy::prelude::*;

use crate::{BEAT, OverlayLines};

/// The slowest the clock goes, of real time: an engine at 1,500 rpm turns in 1.3 s.
const SLOWEST: f64 = 1.0 / 32.0;

/// `Space`, `,` and `.`; the overlay says when the lab is held or slowed. No beat is due while the clock stands
/// ([`crate::beat`]).
pub(crate) fn toggle(
    keys: Res<ButtonInput<KeyCode>>,
    mut time: ResMut<Time<Virtual>>,
    mut lines: ResMut<OverlayLines>,
) {
    if keys.just_pressed(KeyCode::Space) {
        if time.is_paused() {
            time.unpause();
            lines.0.remove("held");
        } else {
            time.pause();
            lines.0.insert("held", "held still (Space goes on, . one beat)".to_owned());
        }
    }
    let faster = keys.just_pressed(KeyCode::Period);
    if faster && time.is_paused() {
        time.advance_by(BEAT);
        return;
    }
    if !faster && !keys.just_pressed(KeyCode::Comma) {
        return;
    }
    let speed = time.relative_speed_f64() * if faster { 2.0 } else { 0.5 };
    let speed = speed.clamp(SLOWEST, 1.0);
    time.set_relative_speed_f64(speed);
    if speed < 1.0 {
        lines.0.insert("slowed", format!("slowed to 1/{:.0} of real time (. faster)", 1.0 / speed));
    } else {
        lines.0.remove("slowed");
    }
}
