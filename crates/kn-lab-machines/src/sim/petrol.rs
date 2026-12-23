//! Bench 1's petrol engine on its dynamometer: its keys.

use kn_stress::machines::petrol::PetrolStand;

use super::Act;

/// Does `act` to the stand and says what it did.
pub(super) fn act_petrol(act: Act, s: &mut PetrolStand, note: &mut String) {
    let either = |yes: bool, one: &'static str, other: &'static str| if yes { one } else { other };
    let word = match act {
        Act::Start => either(s.turn_key(), "its key is turned", "its key is off"),
        Act::LoadUp | Act::LoadDown => {
            *note = format!("its throttle stands {:.1} % open", 100.0 * s.press(act == Act::LoadUp));
            return;
        }
        Act::ShiftUp | Act::ShiftDown => {
            *note = format!("held at {:.0} rpm", s.hold(act == Act::ShiftUp));
            return;
        }
        Act::Charge => {
            *note = format!("it runs on {}", s.next_fuel());
            return;
        }
        Act::Weaken => match s.rest() {
            Some(true) => "half of it may rest at a light load",
            Some(false) => "all of it works all the time",
            None => "it has nothing to rest its cylinders with",
        },
        Act::Nail => {
            let off = s.pull_plug();
            *note = if off == 0 { "its plugs' leads are all on".to_owned() } else { format!("{off} plugs dead") };
            return;
        }
        Act::Jam => either(s.crack(), "its exhaust manifold is cracked", "its exhaust manifold is mended"),
        Act::Colder | Act::Warmer => {
            either(s.stand(), "it stood out all night at -5 °C", "it stood through a mild day")
        }
        Act::Glow => either(s.heat(), "its block heater is plugged in", "its block heater is out"),
        Act::Reset => either(s.renew(), "a new catalyst", "it has no catalyst"),
        _ => return,
    };
    word.clone_into(note);
}
