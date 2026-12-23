//! Bench 4's towed compressor: its keys.

use kn_stress::machines::air::{SiteAir, Unit, Wrenching};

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
        Act::Batteries => {
            if s.rust_nut() {
                "ten salted years: the wheel nut has rusted fast"
            } else {
                "a new stud and nut"
            }
        }
        Act::Charge => {
            if s.soak_nut() {
                "penetrating oil has soaked into the wheel nut"
            } else {
                "the wheel nut has no rust to soak"
            }
        }
        Act::Unplug => {
            s.swap_lead();
            if s.thin() { "the wrench is on 30 m of 6 mm hose" } else { "the wrench is on 10 m of 13 mm hose" }
        }
        Act::Nail => {
            s.fit(s.unit().next());
            match s.unit() {
                Unit::None => "nothing between the wrench and the line",
                Unit::Large => "the wrench is behind a filter, regulator and lubricator of its size",
                Unit::Small => "the wrench is behind an airbrush's small regulator",
            }
        }
        Act::Reset => match s.drain() {
            Some(true) => "its bowl is drained",
            Some(false) => "its bowl is ICE: it will not drain",
            None => "it has no bowl to drain",
        },
        Act::Glow => {
            if s.stick() {
                "its regulator is STUCK open"
            } else {
                "its regulator works again"
            }
        }
        Act::Open => {
            if s.seize() {
                "five years untried in damp air: its safety valve has rusted SHUT"
            } else {
                "its safety valve is new"
            }
        }
        Act::Weaken => {
            s.neglect(3.0);
            "three more years with no one draining its bottle"
        }
        Act::Sharing => {
            if s.weather() {
                "a frosty night"
            } else {
                "a mild day"
            }
        }
        _ => return,
    };
    word.clone_into(note);
}
