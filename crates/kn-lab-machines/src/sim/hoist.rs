//! Bench 3's hoist: its keys.

use kn_stress::machines::hoist::Hoist;

use super::Act;

/// Does `act` to the hoist and says what it did.
pub(super) fn act_hoist(act: Act, h: &mut Hoist, note: &mut String) {
    let word = match act {
        Act::LoadUp | Act::LoadDown => {
            let way = if act == Act::LoadUp { 1.0 } else { -1.0 };
            h.press(if h.button() * way < 0.0 { 0.0 } else { way });
            match h.button() {
                b if b > 0.0 => "the hoist lifts",
                b if b < 0.0 => "the hoist lowers",
                _ => "the button is let go",
            }
        }
        Act::Start => {
            h.reset();
            "the drive is reset"
        }
        Act::Jam => {
            if h.burn() {
                "its braking resistor is burnt out"
            } else {
                "a new braking resistor"
            }
        }
        Act::Nail => {
            if h.oil() {
                "oil has got on its brake"
            } else {
                "its brake is clean"
            }
        }
        _ => return,
    };
    word.clone_into(note);
}
