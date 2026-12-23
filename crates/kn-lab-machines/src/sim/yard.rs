//! Bench 2's switchyard: its keys.

use kn_stress::machines::yard::{Setting, Yard};

use super::Act;

/// Does `act` to the yard and says what it did.
pub(super) fn act_yard(act: Act, y: &mut Yard, note: &mut String) {
    let word = match act {
        Act::Synchronise => {
            if y.throw(0) {
                "the yard's breaker is closed"
            } else {
                "the yard's breaker is open"
            }
        }
        Act::Open => {
            if y.throw(1) {
                "the board's breaker is closed"
            } else {
                "the board's breaker is open"
            }
        }
        Act::LoadUp | Act::LoadDown => {
            let watts = y.push(act == Act::LoadUp);
            *note = format!("the drive takes {:.0} kW", 1e-3 * watts);
            return;
        }
        Act::Nail => {
            y.drop_spanner();
            "a spanner falls across the board's bars"
        }
        Act::Jam => {
            y.set(y.setting().next());
            match y.setting() {
                Setting::Bolted => "the relay is set by the bolted fault",
                Setting::Low => "the relay is set low enough to see an arc",
                Setting::Held => "the relay is set low, and held while it sees an inrush",
            }
        }
        Act::Sharing => {
            if y.maintain() {
                "the board's maintenance switch is on: it trips at two and a half times its rating"
            } else {
                "the board's maintenance switch is off"
            }
        }
        Act::Unplug => {
            *y = Yard::new(!y.detuned());
            if y.detuned() { "a bank with a reactor in each step" } else { "a bank of bare capacitors" }
        }
        Act::Excite => {
            y.mend();
            "new cans in every step, new surge protectors and a new drive"
        }
        Act::Fuel => {
            let saw = y.surge();
            *note = format!("lightning strikes near the feeder: the board sees {saw:.0} V");
            return;
        }
        Act::Force => {
            if y.unlead() {
                "a lead is off the relay's current transformers"
            } else {
                "the relay's current transformers have their leads"
            }
        }
        _ => return,
    };
    word.clone_into(note);
}
