//! Bench 2's express: its keys.

use kn_stress::machines::express::Express;
use kn_units::Meters;

use super::Act;

/// What a press asks for more or less, km/h, and takes off its strips.
const STEP: f64 = 40.0;
const WORN: Meters = Meters::new(0.0055);

/// Does `act` to the express and says what it did.
pub(super) fn act_express(act: Act, e: &mut Express, note: &mut String) {
    let word = match act {
        Act::LoadUp | Act::LoadDown => {
            let asked = e.ask(if act == Act::LoadUp { STEP } else { -STEP });
            *note = format!("asked for {asked:.0} km/h");
            return;
        }
        Act::Synchronise if e.raise() => "its pantograph goes up, its breaker shut",
        Act::Synchronise => "its pantograph comes down",
        Act::Open => {
            e.close();
            "its breaker is shut"
        }
        Act::Sharing if e.restring() => "under an old, slack line",
        Act::Sharing => "under a new line",
        Act::Nail => {
            e.wear(WORN);
            "a quarter of its strips worn away"
        }
        Act::Excite => {
            e.renew();
            "new carbon strips"
        }
        Act::Fuel if e.puncture() => "its bellows LEAK",
        Act::Fuel => "its bellows are mended",
        _ => return,
    };
    word.clone_into(note);
}
