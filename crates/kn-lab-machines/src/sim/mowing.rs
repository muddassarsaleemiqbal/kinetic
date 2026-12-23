//! Bench 4's disc mower: its keys.

use kn_stress::machines::mowing::{GEARS, Mowing};
use kn_units::Meters;

use super::Act;

/// A stone that costs a knife, and one that costs a hub, m across.
const STONES: [f64; 2] = [0.06, 0.10];

/// Does `act` to the mower and says what it did.
pub(super) fn act_mowing(act: Act, m: &mut Mowing, note: &mut String) {
    *note = match act {
        Act::Start => {
            m.toggle();
            "its PTO's lever is thrown".to_owned()
        }
        Act::ShiftUp | Act::ShiftDown => {
            m.shift(if act == Act::ShiftUp { m.gear() + 1 } else { m.gear().saturating_sub(1) });
            m.gear()
                .checked_sub(1)
                .and_then(|g| GEARS.get(g))
                .map_or_else(|| "it stands".to_owned(), |kmh| format!("in the gear for {kmh:.0} km/h"))
        }
        Act::Jam | Act::Nail => {
            let [small, big] = STONES;
            let across = if act == Act::Jam { small } else { big };
            // Before the discs in turn, from the middle out.
            let disc = (3 + 3 * m.laid()) % m.bar().discs().len();
            m.lay(disc, Meters::new(across));
            format!("a stone of {:.0} cm lies before disc {}", 100.0 * across, disc + 1)
        }
        Act::Unplug => {
            let slow = !m.slow();
            let Some(other) = Mowing::new(slow) else { return };
            *m = other;
            if slow { "on the 540 rpm stub: its knives go at half their speed" } else { "on the 1,000 rpm stub" }
                .to_owned()
        }
        Act::Reset => {
            m.mend();
            "new knives and hubs".to_owned()
        }
        _ => return,
    };
}
