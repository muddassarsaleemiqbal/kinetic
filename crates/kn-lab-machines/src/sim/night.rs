//! Bench 4's cab on a winter night: its keys.

use kn_stress::machines::night::NightCab;

use super::Act;

/// The short runs that `H` lets go by, two winters of one a day.
const RUNS: u32 = 300;

/// Does `act` to the cab and says what it did.
pub(super) fn act_night(act: Act, c: &mut NightCab, note: &mut String) {
    *note = match act {
        Act::Start => {
            c.on = !c.on;
            if c.on { "its heater is on" } else { "its heater is off: its fan runs on till it is cold" }.to_owned()
        }
        Act::LoadUp | Act::LoadDown => {
            c.set = (c.set + if act == Act::LoadUp { 2.0 } else { -2.0 }).clamp(6.0, 30.0);
            format!("its thermostat is set to {:.0} \u{b0}C", c.set)
        }
        Act::Jam => {
            c.coat = !c.coat;
            if c.coat { "a coat lies over its outlet" } else { "its outlet is clear" }.to_owned()
        }
        Act::Nail => {
            c.dry = !c.dry;
            if c.dry { "its tank is dry" } else { "its tank is filled" }.to_owned()
        }
        Act::Unplug => {
            c.tire();
            "its batteries are nearly flat".to_owned()
        }
        Act::Sharing => {
            c.short_runs(RUNS);
            format!("{RUNS} mornings of eight minutes each go by")
        }
        Act::Reset => {
            c.mend();
            "its burner is scraped clean".to_owned()
        }
        _ => return,
    };
}
