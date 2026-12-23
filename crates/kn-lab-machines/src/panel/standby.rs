//! Bench 2's standby power on the panel.

use kn_couple_machines::UpsState;
use kn_stress::machines::standby::Standby;

use super::Tone;

pub(super) fn standby_lines(s: &Standby) -> Vec<(String, Tone)> {
    let r = s.reading();
    let (word, tone) = match r.position {
        0 if r.mains > 0.8 => ("on the mains", Tone::Good),
        0 => ("DARK: waiting for the set", Tone::Bad),
        1 => ("open between the two", Tone::Busy),
        _ => ("on the set", Tone::Busy),
    };
    let set = match (r.set.closed, r.set.rpm > 5.0, r.set.fuelled) {
        (true, ..) => "running",
        (false, true, true) => "starting",
        (false, true, false) => "stopping",
        _ => "at rest",
    };
    let (watts, var) = r.draws;
    let ups = match r.ups.state {
        UpsState::Mains => ("off the board", Tone::Good),
        UpsState::Battery => ("ON ITS BATTERY", Tone::Busy),
        UpsState::Flat => ("FLAT", Tone::Bad),
        UpsState::Tripped => ("TRIPPED", Tone::Bad),
    };
    let (runs, outputs) = r.panel;
    let pump = |k: usize| {
        let on = outputs.get(k).copied().unwrap_or(false);
        format!("{} ({:.0} rpm)", if on { "on" } else { "off" }, r.pumps.get(k).copied().unwrap_or(0.0))
    };
    vec![
        (
            format!(
                "bench 2, a site with standby power: mains {:.0} V, board {:.0} V, {word}",
                400.0 * r.mains,
                400.0 * r.board
            ),
            tone,
        ),
        (
            format!(
                "the set is {set}: {:.0} rpm, {:.1} Hz, {:.0} V, {:.0} kW",
                r.set.rpm,
                r.set.hertz,
                400.0 * r.set.volts,
                1e-3 * r.set.power
            ),
            if r.set.closed { Tone::Good } else { Tone::Plain },
        ),
        (
            format!(
                "the board draws {:.0} kW and {:.0} kvar, power factor {:.2}, {:.1} kvar of capacitors in",
                1e-3 * watts,
                1e-3 * var,
                r.factor(),
                1e-3 * r.bank
            ),
            if r.factor() < 0.9 && watts > 1e3 { Tone::Busy } else { Tone::Plain },
        ),
        (
            match r.contactors {
                (0, rushed, welds) => {
                    format!("the last step went in with {rushed:.0} A; {welds:.0} would weld its contactor")
                }
                (n, rushed, _) => format!("{n} OF ITS CONTACTORS HAVE WELDED SHUT, {rushed:.0} A at the last"),
            },
            if r.contactors.0 > 0 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "UPS {}: {:.0} W out, battery {:.0} V, {:.0} % full",
                ups.0,
                r.ups.watts,
                r.ups.battery,
                100.0 * r.ups.charge
            ),
            ups.1,
        ),
        (
            if runs {
                format!("the controller runs; pump one {}, pump two {}", pump(0), pump(1))
            } else {
                "the controller is OFF or starting".to_owned()
            },
            if runs { Tone::Good } else { Tone::Bad },
        ),
        (
            format!("pit {:.2} m of 2.4; {:.0} L over its brim", r.level, 1e3 * r.over),
            if r.over > 0.0 { Tone::Bad } else { Tone::Plain },
        ),
    ]
}
