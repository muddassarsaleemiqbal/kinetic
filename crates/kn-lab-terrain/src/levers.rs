//! The digger's levers in a person's hands: the arrows are its left lever (the house round, the stick out and in), `I`,
//! `K`, `J` and `L` its right one (the boom up and down, the bucket curled and opened), `Y` and `H` its tracks ahead and
//! back and `B` and `N` its turning on them. The first of them pressed takes the levers from its operator, whose digging
//! cycle waits until `G` gives them back. A key held puts its lever over as far as it goes; the valve behind it opens as
//! fast as a hand moves it (`kn_stress::machines::digger`), and the oil does the rest.

use bevy::prelude::*;
use kn_stress::machines::digger::{Cabs, Hands, Left, Reading};

use crate::sim::Lab;

/// Each lever's two keys: over to plus one, and to minus one.
const ARM: [[KeyCode; 2]; 4] = [
    [KeyCode::ArrowLeft, KeyCode::ArrowRight],
    [KeyCode::KeyI, KeyCode::KeyK],
    [KeyCode::ArrowUp, KeyCode::ArrowDown],
    [KeyCode::KeyL, KeyCode::KeyJ],
];
const TRACKS: [[KeyCode; 2]; 2] = [[KeyCode::KeyY, KeyCode::KeyH], [KeyCode::KeyB, KeyCode::KeyN]];
/// The keys, for the panel.
const HELP: &str =
    "arrows slew, stick  I K boom  J L bucket  Y H drive  B N turn  U a frosty weekend (Shift: a hot one)";

/// Where the held keys put a lever.
fn over(keys: &ButtonInput<KeyCode>, [plus, minus]: [KeyCode; 2]) -> f64 {
    f64::from(i8::from(keys.pressed(plus)) - i8::from(keys.pressed(minus)))
}

/// Puts the bench's first digger's levers where the keys have them. `U` leaves it out over a frosty weekend, and with Shift over a hot one.
pub(crate) fn pull(keys: Res<ButtonInput<KeyCode>>, lab: Res<Lab>) {
    let Some(cabs) = lab.cabs() else { return };
    if keys.just_pressed(KeyCode::KeyU) {
        let hot = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
        cabs.leave(0, if hot { Left::Summer } else { Left::Frost });
    }
    let taken = cabs.taken(0);
    if taken && keys.just_pressed(KeyCode::KeyG) {
        cabs.take(0, None);
    } else if taken || keys.any_pressed(ARM.into_iter().chain(TRACKS).flatten()) {
        let hands = Hands { arm: ARM.map(|k| over(&keys, k)), tracks: TRACKS.map(|k| over(&keys, k)) };
        cabs.take(0, Some(hands));
    }
}

/// The panel's lines: whose hands the levers are in, and the first digger's instruments.
pub(crate) fn lines(cabs: &Cabs) -> Vec<String> {
    let whose =
        if cabs.taken(0) { "in your hands (G gives them back)" } else { "in its operator's (any key takes them)" };
    let mut out = vec![format!("levers {whose}: {HELP}\n")];
    out.extend(cabs.readings().first().map(gauges));
    out
}

/// A digger's instruments: its engine and its pump, what its rams push and what stands on its bucket.
fn gauges(r: &Reading) -> String {
    let push = |k: usize| r.rams.get(k).copied().unwrap_or(0.0) / 1e3;
    format!(
        "engine {:.0} rpm, pump {:.0} bar {:.0} L/min, its oil at {:.0} °C; boom {:.0}, stick {:.0}, bucket {:.0} kN; ground under the bucket {:.0} \
         kN; leaning {:.1} deg\n",
        r.rpm,
        r.bar,
        r.flow,
        r.oil.0,
        push(0) + push(1),
        push(2),
        push(3),
        r.floor / 1e3,
        r.tilt.to_degrees()
    )
}
