//! Bench 4's bucket elevator: its keys.

use kn_stress::machines::elevator::Elevator;

use super::Act;

/// What a press feeds it more or less, t/h.
const FEEDS: f64 = 10.0;

/// Does `act` to the elevator and says what it did.
pub(super) fn act_elevator(act: Act, e: &mut Elevator, note: &mut String) {
    let either = |yes: bool, one: &'static str, other: &'static str| if yes { one } else { other };
    let word = match act {
        Act::Start => {
            e.switch();
            either(e.on(), "its motor is switched on", "its motor is switched off, or its relay reset")
        }
        Act::LoadUp | Act::LoadDown => {
            let feed = e.feed(if act == Act::LoadUp { FEEDS } else { -FEEDS });
            *note = format!("fed {feed:.0} t/h");
            return;
        }
        Act::Jam => either(e.jam(), "a stick falls into its boot", "the stick is pulled out"),
        Act::Pump => either(e.oil(), "its chain is oiled", "its chain runs DRY"),
        Act::Sharing => {
            let longer = e.wear();
            *note = format!("2,000 hours on: its chain is {:.2} % longer", 100.0 * longer);
            return;
        }
        Act::ShiftUp => {
            e.take_up();
            "its chain's slack is taken up"
        }
        Act::Unplug => either(e.tension() > 0.0, "a sprung tensioner on its slack side", "no tensioner"),
        Act::Nail => {
            e.crack();
            "one of its links is cracked"
        }
        Act::Reset => {
            e.renew();
            "a new chain"
        }
        Act::Weaken => either(e.fit_backstop(), "its backstop is fitted", "its backstop is taken off"),
        Act::Open => either(e.bridge(), "its motion switch works", "its motion switch is bridged"),
        Act::Batteries => {
            e.take_relay();
            "its motor's overload relay is taken out"
        }
        Act::Glow => either(e.panel(), "panels are fitted to its casing", "its casing has NO panels"),
        Act::Soak => either(e.draw_off(), "a fan draws its dust off", "the fan that draws its dust off stands"),
        _ => return,
    };
    word.clone_into(note);
}
