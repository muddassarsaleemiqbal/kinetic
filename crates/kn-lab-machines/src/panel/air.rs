//! Bench 4's towed compressor, its breakers and its wrench.

use kn_stress::machines::air::{SiteAir, Unit, Wrenching};

use super::Tone;

pub(super) fn air_lines(s: &SiteAir) -> Vec<(String, Tone)> {
    let r = s.reading();
    let (rpm, torque) = r.engine;
    let (word, tone) = match (r.cranking, rpm > 500.0) {
        (true, _) => ("its starter turning it", Tone::Busy),
        (false, true) => ("running", Tone::Good),
        (false, false) => ("stopped", Tone::Plain),
    };
    let (free, open, power) = r.delivery;
    let (count, reaches, rate, energy) = r.breakers;
    let (at_wrench, cold, blows, last) = r.wrench;
    let (preload, holds, parted) = r.nut;
    let hose = if s.thin() { "30 m of 6 mm hose" } else { "10 m of 13 mm hose" };
    let way = match s.wrenching() {
        Wrenching::Idle => "let go",
        Wrenching::On => "doing up",
        Wrenching::Off => "undoing",
    };
    vec![
        (format!("bench 4, a towed compressor, {word}: {rpm:.0} rpm, {torque:.0} N·m, tried {} times", r.tries), tone),
        (
            format!("starting bottle {:.1} bar; line {:.1} bar", r.bottle, r.line),
            if r.line < 6.0 && rpm > 500.0 { Tone::Bad } else { Tone::Plain },
        ),
        (format!("gives {free:.1} m³/min of free air, inlet {:.0} % open, {power:.0} kW", 100.0 * open), Tone::Plain),
        (
            if count == 0 {
                "no breaker at work".to_owned()
            } else {
                format!("{count} breakers at {reaches:.1} bar: {rate:.0} blows/s of {energy:.0} J each")
            },
            if count > 0 && reaches < 5.5 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "wrench {way} on {hose}: {at_wrench:.1} bar, {blows} blows, the last {last:.0} N·m, exhaust {cold:.0} °C"
            ),
            Tone::Plain,
        ),
        treated(s),
        (
            if parted {
                "the wheel nut's stud HAS PARTED".to_owned()
            } else {
                format!("wheel nut clamps {preload:.0} kN and holds {holds:.0} N·m")
            },
            if parted || preload <= 0.0 { Tone::Bad } else { Tone::Plain },
        ),
    ]
}

/// What stands on the wrench's lead, and what the water does.
fn treated(s: &SiteAir) -> (String, Tone) {
    let r = s.reading();
    let (water, oil, iced) = r.bowl;
    let (film, cold) = r.film;
    let unit = match s.unit() {
        Unit::None => "no unit on its lead".to_owned(),
        Unit::Large => format!("its own unit: bowl {:.0} % water, oil {:.0} %", 100.0 * water, 100.0 * oil),
        Unit::Small => format!("an airbrush's unit: bowl {:.0} % water, oil {:.0} %", 100.0 * water, 100.0 * oil),
    };
    let ice = if iced { ", FROZEN" } else { "" };
    (
        format!("{unit}{ice}; {:.0} % of the oil on its vanes, {}", 100.0 * film, if cold { "frost" } else { "mild" }),
        if iced || film < 0.5 { Tone::Bad } else { Tone::Plain },
    )
}
