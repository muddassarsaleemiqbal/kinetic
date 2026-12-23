//! Bench 2's searchlight: its keys.

use kn_stress::machines::searchlight::Searchlight;

use super::Act;

/// What a press puts its lamp's relay through: nights, and the rush of each, A.
const NIGHTS: u32 = 10_000;
const RUSH: f64 = 80.0;

/// Does `act` to the searchlight and says what it did.
pub(super) fn act_searchlight(act: Act, s: &mut Searchlight, note: &mut String) {
    let word = match act {
        Act::LoadUp | Act::LoadDown => {
            let way = if act == Act::LoadUp { 1.0 } else { -1.0 };
            s.tilt(if s.way() * way < 0.0 { 0.0 } else { way });
            match s.way() {
                w if w > 0.0 => "the jack runs out",
                w if w < 0.0 => "the jack runs in",
                _ => "the jack is let go",
            }
        }
        Act::ShiftUp | Act::ShiftDown => {
            let speed = s.turn(act == Act::ShiftUp);
            *note = format!("the turntable goes at {speed:.0} r/min");
            return;
        }
        Act::Nail => {
            let dirty = s.foul();
            *note = if dirty > 0.0 {
                format!("dirt over {:.0} % of its rings", 100.0 * dirty)
            } else {
                "clean rings and new brushes".to_owned()
            };
            return;
        }
        Act::Charge => {
            if s.switch() {
                "the lamp's switch is on"
            } else {
                "the lamp's switch is off"
            }
        }
        Act::Soak => {
            if s.swap_relay() {
                "a relay of 10 A for its lamp: a cold filament takes five times that"
            } else {
                "a relay of 40 A for its lamp"
            }
        }
        Act::Batteries => {
            s.nights(NIGHTS, RUSH);
            "ten thousand nights more on its relay's contacts"
        }
        Act::Unplug => {
            if s.plug() {
                "its plug clicks home"
            } else {
                "its plug is left not quite home"
            }
        }
        Act::Sharing => {
            if s.rough() {
                "onto a bad road"
            } else {
                "off the bad road"
            }
        }
        Act::Jam => {
            if s.bridge() {
                "the jack's limit switches work"
            } else {
                "the jack's limit switches are bridged"
            }
        }
        Act::Fuel => {
            s.freeze();
            "its rod is frozen in"
        }
        Act::Synchronise => {
            let load = s.weigh();
            *note = format!("the light puts {load:.0} N on its rod");
            return;
        }
        Act::Excite => {
            s.mend();
            "new fuses, and its plug home"
        }
        _ => return,
    };
    word.clone_into(note);
}
