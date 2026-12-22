//! Bench 2's dials in a person's hands: `I` and `K` put load on the test tyres and tracks and take it off, `J` and `L` let
//! air out of the tyres and pump them up, `Y` and `H` raise and lower the slip they are driven at, a step a press
//! (`kn_stress::terrain::benches::Setting`), while they run.

use bevy::prelude::*;
use kn_stress::terrain::benches::{Dials, Setting};

use crate::sim::Lab;

/// Each dial's two keys: up and down.
const KEYS: [[KeyCode; 2]; 3] =
    [[KeyCode::KeyI, KeyCode::KeyK], [KeyCode::KeyL, KeyCode::KeyJ], [KeyCode::KeyY, KeyCode::KeyH]];

/// Turns the dials by the keys just pressed.
pub(crate) fn turn(keys: Res<ButtonInput<KeyCode>>, lab: Res<Lab>) {
    let Some(dials) = lab.dials() else { return };
    let by = KEYS.map(|[up, down]| f64::from(i8::from(keys.just_pressed(up)) - i8::from(keys.just_pressed(down))));
    if by.iter().any(|b| *b != 0.0) {
        dials.set(dials.read().stepped(by));
    }
}

/// The panel's line: what they are set to, and the keys.
pub(crate) fn line(dials: &Dials) -> String {
    let Setting { load, bar, slip } = dials.read();
    format!("tyres under {load:.0} kN (I K) at {bar:.1} bar (J L), slip {:.0} % (Y H)\n", 100.0 * slip)
}
