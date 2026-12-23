//! Bench 1's gas turbine: its keys.

use kn_stress::machines::turbine::TestStand;

use super::Act;

/// The brake's step, a share of full power's torque.
const STEP: f64 = 0.2;

/// Does `act` to the stand and says what it did.
pub(super) fn act_turbine(act: Act, s: &mut TestStand, note: &mut String) {
    let either = |yes: bool, one: &'static str, other: &'static str| if yes { one } else { other };
    let word = match act {
        Act::Start => either(s.press(), "its starter turns it and its igniter sparks", "its fuel is shut"),
        Act::LoadUp | Act::LoadDown => {
            let takes = s.load(if act == Act::LoadUp { STEP } else { -STEP });
            *note = format!("its brake takes {:.0} % of full power's torque", 100.0 * takes);
            return;
        }
        Act::Colder | Act::Warmer => s.next_day(),
        Act::Throttle => either(s.chop(), "its lever is pulled back to idle", "its lever is pushed to flight"),
        Act::Jam => {
            s.bird();
            "a bird went down its intake"
        }
        Act::Weaken => {
            either(s.enrich(), "its fuel control may give too much", "its fuel control's upper stop is right")
        }
        Act::Pump => either(s.starve(), "its fuel control may shut too far", "its fuel control's lower stop is right"),
        Act::Glow => either(
            s.hurry(),
            "its fuel will be opened as soon as it turns",
            "its fuel will be opened at 12 % of its speed",
        ),
        Act::Unplug => either(
            s.deafen(),
            "its fuel control no longer feels its output turn",
            "its fuel control feels its output turn",
        ),
        Act::Open => either(s.untrip(), "its overspeed trip is OFF", "its overspeed trip is on"),
        Act::Nail => {
            s.shear();
            "the coupling to its flywheel has sheared"
        }
        _ => return,
    };
    word.clone_into(note);
}
