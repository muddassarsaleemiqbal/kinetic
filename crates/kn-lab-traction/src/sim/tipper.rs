//! Bench 8: a tipper that puts its bed up across a slope (`kn_stress::traction::bench::car::Tipper`).

use kn_stress::traction::bench::car::{Parked, Tipper};

use super::Act;
use crate::palette::Tone;

/// Physics steps in a 60 fps frame.
const STEPS: u32 = 4;
/// The slopes it is parked across, degrees: a key's step, the least and the most.
const SLOPES: [f64; 3] = [5.0, 0.0, 20.0];
/// Set up first: a slope it stands on with its bed down, and goes over on with it up.
pub(crate) const FIRST: Parked = Parked { slope: 20.0 * core::f64::consts::PI / 180.0, runs: false };

/// Does what a key asks; returns whether the bench must be built again.
pub(super) fn act(act: Act, p: &mut Parked) -> bool {
    let before = *p;
    let [by, least, most] = SLOPES;
    let to = |d: f64| (libm::round(p.slope.to_degrees()) + d).clamp(least, most).to_radians();
    match act {
        Act::Next => p.runs = !p.runs,
        Act::Less => p.slope = to(-by),
        Act::More => p.slope = to(by),
        _ => {}
    }
    *p != before
}

/// One 60 fps frame. True once it is over and must start again.
pub(super) fn frame(tipper: &mut Tipper) -> bool {
    (0..STEPS).fold(false, |over, _| tipper.step() || over)
}

/// What it does.
pub(crate) fn lines(tipper: &Tipper) -> Vec<(String, Tone)> {
    let (p, r) = (tipper.parked(), tipper.reading());
    let load = if p.runs { "dry sand" } else { "sticky clay" };
    let (bar, stage) = tipper.ram();
    let [low, high] = r.loads.map(|n| n / 1e3);
    let stands = if r.over {
        ("it has gone over".to_owned(), Tone::Bad)
    } else {
        let tone = if high < 0.1 * (low + high) { Tone::Bad } else { Tone::Plain };
        (
            format!("{low:.0} kN on its low wheels, {high:.0} on its high ones; it leans {:.1}°", r.lean.to_degrees()),
            tone,
        )
    };
    vec![
        (
            format!("bench 8, a tipper with 10 t of {load} parked across a slope of {:.0}°", p.slope.to_degrees()),
            Tone::Plain,
        ),
        (
            format!(
                "bed at {:.0}°, ram on stage {stage} at {bar:.0} bar, {:.1} t in it",
                r.bed.to_degrees(),
                r.left / 1e3
            ),
            Tone::Plain,
        ),
        stands,
    ]
}
