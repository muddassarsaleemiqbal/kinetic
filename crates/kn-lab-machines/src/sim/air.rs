//! Bench 4's towed compressor: its keys.

use kn_stress::machines::air::{SiteAir, Wrenching};

use super::Act;

/// Does `act` to the site's air, `count` breakers at work on it now, and says what it did.
pub(super) fn act_air(act: Act, s: &mut SiteAir, note: &mut String) {
    let count = s.breakers();
    let turn = |s: &mut SiteAir, way: Wrenching| s.wrench(if s.wrenching() == way { Wrenching::Idle } else { way });
    let word = match act {
        Act::Start => {
            s.turn_key();
            return;
        }
        Act::LoadUp => {
            s.set_breakers(count + 1);
            return;
        }
        Act::LoadDown => {
            s.set_breakers(count.saturating_sub(1));
            return;
        }
        Act::Pump => {
            turn(s, Wrenching::On);
            if s.wrenching() == Wrenching::On { "the wrench does the wheel nut up" } else { "the wrench is let go" }
        }
        Act::Jam => {
            turn(s, Wrenching::Off);
            if s.wrenching() == Wrenching::Off { "the wrench undoes the wheel nut" } else { "the wrench is let go" }
        }
        Act::Unplug => {
            s.swap_lead();
            if s.thin() { "the wrench is on 30 m of 6 mm hose" } else { "the wrench is on 10 m of 13 mm hose" }
        }
        _ => return,
    };
    word.clone_into(note);
}
