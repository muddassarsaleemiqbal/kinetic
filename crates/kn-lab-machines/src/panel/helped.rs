//! Bench 4's power steering on the panel.

use kn_stress::machines::helped::{Helped, Underfoot};

use super::Tone;

pub(super) fn helped_lines(h: &Helped) -> Vec<(String, Tone)> {
    let r = h.reading();
    let warn = |bad: bool| if bad { Tone::Bad } else { Tone::Plain };
    let ground = if h.ground == Underfoot::Ice { "on ice" } else { "on dry asphalt" };
    let how = if h.rolls > 0.0 { "creeping" } else { "parked" };
    let (angle, _, pulls) = r.hands;
    let [full, air, heat, spoilt] = r.state;
    vec![
        (format!("bench 4, a light truck's power steering, {how} {ground}"), Tone::Good),
        (
            format!("the driver pulls {pulls:.0} N m, the wheel at {:+.0} degrees", angle.to_degrees()),
            if pulls > 15.0 { Tone::Bad } else { Tone::Good },
        ),
        (format!("lock to lock took {:.1} s and {:.0} N m at most", r.lap.0, r.lap.1), warn(r.lap.1 > 15.0)),
        (
            format!(
                "the front wheels ask the rack for {:.1} kN, the oil gives {:.1}",
                1e-3 * r.wheels.1,
                1e-3 * r.oil.0
            ),
            Tone::Plain,
        ),
        (
            format!(
                "engine {:.0} rev/min; the pump gives {:.1} L/min at {:.0} bar{}",
                r.engine * 9.549_3,
                r.pump.flow.value() * 6e4,
                r.oil.1 * 1e-5,
                if r.pump.slips { ", its belt SLIPS" } else { "" }
            ),
            warn(r.pump.slips),
        ),
        (
            format!(
                "its reservoir {:.0} % full, {:.0} % air in its oil, it groans {:.1}",
                100.0 * full,
                100.0 * air,
                r.pump.groans
            ),
            warn(air > 0.05),
        ),
        (
            format!("oil {heat:.0} \u{b0}C, its seals {:.0} % spoilt", 100.0 * spoilt),
            warn(heat > 135.0 || spoilt > 0.1),
        ),
    ]
}
