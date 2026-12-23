//! Bench 4's scooter: its keys.

use kn_stress::machines::scooter::Scooter;

use super::Act;

/// What a press gives its throttle, and its hill.
const STEPS: (f64, f64) = (0.25, 0.04);

/// Does `act` to the scooter and says what it did.
pub(super) fn act_scooter(act: Act, s: &mut Scooter, note: &mut String) {
    let either = |yes: bool, one: &'static str, other: &'static str| if yes { one } else { other };
    let word = match act {
        Act::Start => either(s.start(), "its engine is started", "its engine is switched off"),
        Act::LoadUp | Act::LoadDown => {
            let open = s.open(if act == Act::LoadUp { STEPS.0 } else { -STEPS.0 });
            *note = format!("its throttle {:.0} % open", 100.0 * open);
            return;
        }
        Act::ShiftUp | Act::ShiftDown => {
            let climbs = s.tilt(if act == Act::ShiftUp { STEPS.1 } else { -STEPS.1 });
            *note = format!("the road climbs {:.0} %", 100.0 * climbs);
            return;
        }
        Act::Jam => either(s.brake(), "its brakes are pulled", "its brakes are let go"),
        Act::Sharing => {
            let mass = s.next_rollers();
            *note = format!("six rollers of {:.1} g", 1e3 * mass / 6.0);
            return;
        }
        Act::Weaken => either(s.tire(), "a TIRED back spring", "a new back spring"),
        Act::Pump => {
            s.ford();
            "it rides through a ford: its belt is wet"
        }
        Act::Nail => {
            s.wear();
            "its belt is 0.75 mm narrower"
        }
        Act::Unplug => either(s.rust(), "its cables have RUSTED", "new cables"),
        Act::Open => {
            s.freeze();
            "a wet night's frost: its brake cable is frozen in"
        }
        Act::Batteries => {
            s.fray();
            "its brake cable is frayed"
        }
        Act::Reset => {
            s.renew();
            "a new belt"
        }
        Act::Glow => {
            s.damp_day();
            let (celsius, humidity, _) = s.reading().day;
            *note = format!("the day is {celsius:.0} °C at {:.0} % humidity", 100.0 * humidity);
            return;
        }
        Act::Charge => {
            s.winter_flap();
            either(s.reading().day.2, "its winter flap is open: warm air off the cylinder", "its winter flap is shut")
        }
        _ => return,
    };
    word.clone_into(note);
}
