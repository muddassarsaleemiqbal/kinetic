//! Bench 2's standby power: its keys.

use kn_stress::machines::standby::Standby;

use super::Act;

/// Does `act` to the site and says what it did.
pub(super) fn act_standby(act: Act, s: &mut Standby, note: &mut String) {
    let word = match act {
        Act::Synchronise => {
            if s.cut() {
                "the mains are back"
            } else {
                "the mains have failed"
            }
        }
        Act::LoadUp | Act::LoadDown => {
            let runs = s.pour(act == Act::LoadUp);
            *note = format!("{:.0} L/s run into the pit", 1e3 * runs);
            return;
        }
        Act::Unplug => {
            if s.swap_supply() {
                "the panel hangs on the UPS"
            } else {
                "the panel hangs on the board: it goes dark with it"
            }
        }
        Act::Fuel => {
            if s.starve() {
                "the set's tank is filled"
            } else {
                "the set's tank is dry"
            }
        }
        Act::Force => {
            if s.swap_contactors() {
                "the bank has contactors with resistance wire"
            } else {
                "the bank has plain contactors"
            }
        }
        Act::Excite => {
            if s.hand() {
                "the bank is switched to hand: all of it stays in"
            } else {
                "the bank is on its regulator"
            }
        }
        Act::Sharing => {
            if s.stop_works() {
                "the works stand for the night"
            } else {
                "the works are at work"
            }
        }
        _ => return,
    };
    word.clone_into(note);
}
