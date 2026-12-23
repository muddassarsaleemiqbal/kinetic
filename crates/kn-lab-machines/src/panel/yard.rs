//! Bench 2's switchyard on the panel.

use kn_stress::machines::yard::{Setting, Yard};

use super::Tone;

pub(super) fn yard_lines(y: &Yard) -> Vec<(String, Tone)> {
    let r = y.reading();
    let [yard, board] = r.closed;
    let word = |closed: bool| if closed { "closed" } else { "OPEN" };
    let (draws, peak) = r.feeds;
    let (seen, count, held) = r.relay;
    let (volts, dirty) = r.board;
    let (watts, var) = r.draws;
    let (on, lost) = r.bank;
    let (burns, arc, burnt, left) = r.arc;
    let set = match y.setting() {
        Setting::Bolted => "set by the bolted fault",
        Setting::Low => "set low for an arc",
        Setting::Held => "set low, held by an inrush",
    };
    let s = watts.hypot(var);
    let [a, b, c] = r.flux;
    let mut lines = vec![
        (
            format!(
                "bench 2, a 630 kVA switchyard: its breaker {}, the board's {}{}",
                word(yard),
                word(board),
                if y.maintenance() { ", its maintenance switch on" } else { "" }
            ),
            if yard && board { Tone::Good } else { Tone::Bad },
        ),
        (
            format!(
                "the feeder gives {draws:.2} of rated, peaks at {peak:.1}; the most since it was closed {:.1}",
                r.inrush
            ),
            if peak > 3.0 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!("the cores' flux to one side {a:+.2} {b:+.2} {c:+.2}; second harmonic {:.0} %", 100.0 * r.second),
            if r.second > 0.15 { Tone::Busy } else { Tone::Plain },
        ),
        (
            format!(
                "relay {set}: sees {seen:.2} of rated, {:.0} % counted{}",
                100.0 * count,
                if held { ", HELD" } else { "" }
            ),
            if held || count > 0.0 { Tone::Busy } else { Tone::Plain },
        ),
        (
            format!(
                "the board at {:.0} V, {:.1} % distorted: {:.0} kW, power factor {:.2}, the drive {:.0} kW",
                400.0 * volts,
                100.0 * dirty,
                1e-3 * watts,
                if s > 1.0 { watts / s } else { 1.0 },
                1e-3 * r.drive
            ),
            if dirty > 0.08 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "{} of 6 steps in, {lost} lost, {} at {:.2} of their rated current",
                on,
                if y.detuned() { "behind reactors" } else { "bare cans" },
                r.cans
            ),
            if lost > 0 || r.cans > 1.3 { Tone::Bad } else { Tone::Plain },
        ),
        (
            if burns {
                format!("AN ARC on the bars: {arc:.1} kA for {burnt:.2} s")
            } else if burnt > 0.0 {
                format!("the arc burnt {burnt:.2} s")
            } else {
                "nothing on the bars".to_owned()
            },
            if burns { Tone::Bad } else { Tone::Plain },
        ),
    ];
    lines.extend(guards(y));
    lines.extend([(
        format!("on whoever holds the spanner {left:.0} J/cm² (5 burns skin); it burns skin to {:.1} m", r.reach),
        if left > 5.0 { Tone::Bad } else { Tone::Plain },
    )]);
    lines
}

/// Its surge protectors and the leads of its relay's current transformers.
fn guards(y: &Yard) -> Vec<(String, Tone)> {
    let r = y.reading();
    vec![
        (
            format!(
                "surge protectors {:.0} % worn, {:.0} °C{}; {}",
                100.0 * r.surge.0,
                r.surge.1,
                if r.surge.2 { ", THEIR WINDOWS RED" } else { "" },
                if r.dead { "THE DRIVE IS DEAD" } else { "the drive is whole" }
            ),
            if r.surge.2 || r.dead { Tone::Bad } else { Tone::Plain },
        ),
        (
            if r.ends > 0.0 {
                format!(
                    "A LEAD OFF the relay's current transformers: {:.1} kV on its ends, the relay blind",
                    1e-3 * r.ends
                )
            } else {
                "the relay's current transformers have their leads".to_owned()
            },
            if r.ends > 0.0 { Tone::Bad } else { Tone::Plain },
        ),
    ]
}
