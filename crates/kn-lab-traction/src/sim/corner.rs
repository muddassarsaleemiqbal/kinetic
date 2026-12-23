//! Bench 7: a pickup's front corner on its own links, on a rig that moves and pushes its foot (`kn_stress::traction::bench::corner`).

use kn_stress::traction::bench::corner::{Bushes, Corner, Push, Setting};

use super::Act;
use crate::palette::Tone;

/// Physics steps in a 60 fps frame.
const STEPS: u32 = 4;
/// What a key raises the rod's end by, m, and how far it goes; and the upper arm's tilt, rad.
const RAISE: [f64; 2] = [0.01, 0.03];
const TILT: f64 = 0.14;

/// Does what a key asks; returns whether the bench must be built again.
pub(super) fn act(act: Act, s: &mut Setting) -> bool {
    let before = *s;
    let [by, most] = RAISE;
    match act {
        Act::Next => s.bushes = s.bushes.next(),
        Act::Sweep => s.push = s.push.next(),
        Act::Less => s.raised = (s.raised - by).max(-most),
        Act::More => s.raised = (s.raised + by).min(most),
        Act::Wear => s.dry = !s.dry,
        Act::Ground => s.tilt = TILT - s.tilt,
        _ => {}
    }
    *s != before
}

/// One 60 fps frame. True once the test is over and must start again.
pub(super) fn frame(corner: &mut Corner) -> bool {
    (0..STEPS).fold(false, |over, _| corner.step() || over)
}

/// What it does.
pub(crate) fn lines(corner: &Corner) -> Vec<(String, Tone)> {
    let (s, r) = (corner.setting(), corner.reading());
    let push = match s.push {
        Push::Bounce => "raised and lowered",
        Push::Steer => "steered",
        Push::Side => "pushed in and out at its foot",
        Push::Brake => "pushed back at its foot by its brake",
    };
    let bushes = match s.bushes {
        Bushes::Hard => "hard bearings",
        Bushes::Rubber => "new rubber bushes",
        Bushes::Torn => "old rubber bushes, the lower arm's rear one torn",
    };
    let mut out =
        vec![(format!("bench 7, a pickup's front right wheel on its links, {push}, on {bushes}"), Tone::Plain)];
    let [back, up, side] = r.push.map(|f| f / 1e3);
    out.push((
        format!(
            "the ground pushes {up:.1} kN up, {side:.1} out, {back:.1} back; the wheel is {:+.0} mm up",
            1e3 * r.stand.up
        ),
        Tone::Plain,
    ));
    let (play, holds, parted) = r.ball;
    if parted {
        out.push(("its LOWER BALL JOINT HAS LET GO: the rig has tripped".to_owned(), Tone::Bad));
    } else if s.dry {
        let words = format!(
            "its lower ball's boot tore 36 000 km ago: {:.1} mm of play, and {:.1} kN pull it out",
            1e3 * play,
            holds / 1e3
        );
        out.push((words, Tone::Busy));
    }
    let angles = |s: &kn_stress::traction::bench::corner::Stand| {
        let side = |x: f64, plus, minus| format!("{:.2}° {}", x.abs().to_degrees(), if x < 0.0 { minus } else { plus });
        format!("leans {}, toes {}", side(s.camber, "out", "in"), side(s.toe, "in", "out"))
    };
    let links = corner.by_links();
    out.push((format!("it {}", angles(&r.stand)), Tone::Plain));
    if let Some(l) = links {
        let give = 1e3 * libm::hypot(r.stand.foot[0] - l.foot[0], r.stand.foot[1] - l.foot[1]);
        out.push((format!("its links alone: {}; its foot has given {give:.1} mm", angles(&l)), Tone::Plain));
    }
    if let Some([ahead, aside]) = corner.links().slopes() {
        let words = format!(
            "roll centre {:.0} mm over the ground; {:.0} % of a brake's push comes off the spring; rod's end {:+.0} mm",
            1e3 * aside * corner.half_track(),
            1e2 * ahead,
            1e3 * s.raised
        );
        out.push((words, Tone::Plain));
    }
    out
}
