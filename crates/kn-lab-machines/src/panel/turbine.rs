//! Bench 1's gas turbine on the panel.

use kn_stress::machines::turbine::{Stage, TestStand};

use super::Tone;

pub(super) fn turbine_lines(s: &TestStand) -> Vec<(String, Tone)> {
    let r = s.reading();
    let bad = |b: bool| if b { Tone::Bad } else { Tone::Plain };
    let (word, tone) = match s.stage() {
        Stage::Off if r.shares[0] > 0.02 => ("running down", Tone::Busy),
        Stage::Off => ("stopped", Tone::Plain),
        Stage::Cranking if s.engine().lit() => ("starting, alight", Tone::Busy),
        Stage::Cranking => ("starting, not lit yet", Tone::Busy),
        Stage::Running => ("running", Tone::Good),
        Stage::Out => ("FLAME OUT", Tone::Bad),
        Stage::Tripped => ("TRIPPED: its output ran too fast", Tone::Bad),
        Stage::Burst => ("its power turbine BURST", Tone::Bad),
    };
    let names = [
        "its control gives too much",
        "its control shuts too far",
        "bent compressor blades",
        "a sheared coupling",
        "its control does not feel its output",
        "NO overspeed trip",
        "fuel opened early",
    ];
    let wrong: Vec<&str> = names.into_iter().zip(s.wrong()).filter(|(_, is)| *is).map(|(n, _)| n).collect();
    let [n1, n2] = r.shares;
    let [first, between] = r.gas;
    let mut out = vec![
        (format!("bench 1, a light helicopter's gas turbine on a water brake; {}", s.name()), Tone::Plain),
        (
            format!(
                "{word}: gas generator {:.0} rpm ({:.0} %), power turbine {:.0} rpm ({:.0} %), output {:.0} rpm",
                r.rpm[0],
                100.0 * n1,
                r.rpm[1],
                100.0 * n2,
                r.rpm[2]
            ),
            tone,
        ),
        (
            format!(
                "brake {:.0} %: {:.0} kW, {:.0} N·m; lever at {}",
                100.0 * s.brake(),
                r.brake.0,
                r.brake.1,
                if s.idles() { "idle" } else { "flight" }
            ),
            Tone::Plain,
        ),
        (
            format!("fuel {:.0} kg/h; {:.2} bar behind its compressor, {:.2} kg/s of air", r.fuel, r.air.0, r.air.1),
            Tone::Plain,
        ),
        (format!("gas {first:.0} °C at its first blades, {between:.0} °C between its turbines"), bad(first > 1_100.0)),
        (
            format!("first blades {:.0} °C, {:.0} % of them burnt away", r.blades.0, 100.0 * r.blades.1),
            bad(r.blades.0 > 1_000.0 || r.blades.1 > 0.005),
        ),
        (
            format!("battery {:.1} V, {:.0} % charged, starter {:.0} A", r.volts.0, 100.0 * r.volts.2, r.volts.1),
            bad(r.volts.0 < 16.0),
        ),
    ];
    if r.surges > 0 {
        out.push((format!("its compressor has SURGED {} times", r.surges), Tone::Bad));
    }
    if !wrong.is_empty() {
        out.push((format!("wrong with it: {}", wrong.join(", ")), Tone::Busy));
    }
    out
}
