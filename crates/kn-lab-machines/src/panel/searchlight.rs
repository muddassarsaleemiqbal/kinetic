//! Bench 2's searchlight on the panel.

use kn_stress::machines::searchlight::Searchlight;

use super::Tone;

pub(super) fn searchlight_lines(s: &Searchlight) -> Vec<(String, Tone)> {
    let r = s.reading();
    let (watts, glow) = r.lamp;
    let (angle, rpm) = r.table;
    let (drop, dirty, lost) = r.rings;
    let (latched, out, ohms, parted) = r.plug;
    let (at, speed) = r.rod;
    let (amps, turns, hot) = r.motor;
    let [whole, own] = r.fuses;
    let (told, welded, gone, burns) = r.relay;
    vec![
        (
            format!("bench 2, a searchlight on a lorry: {watts:.0} W, {:.0} % of its light", 100.0 * glow),
            if glow > 0.7 { Tone::Good } else { Tone::Bad },
        ),
        (
            format!(
                "its relay {}, {:.0} % of its contacts gone, drops {:.2} V{}",
                if told { "is told to close" } else { "is let go" },
                100.0 * gone,
                burns,
                if welded { ", WELDED SHUT" } else { "" }
            ),
            if welded || burns > 0.5 { Tone::Bad } else { Tone::Plain },
        ),
        (format!("turntable at {angle:.0}°, {rpm:.0} rpm"), Tone::Plain),
        (
            format!("slip rings drop {drop:.2} V, {:.0} % dirty, contact lost {lost} times", 100.0 * dirty),
            if lost > 0 && dirty > 0.0 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "plug {}, {out:.1} mm out of 3, {ohms:.0} mΩ, parted {parted} times{}",
                if latched { "latched" } else { "NOT LATCHED" },
                if s.shaken() { ", on a bad road" } else { "" }
            ),
            if latched { Tone::Plain } else { Tone::Bad },
        ),
        (
            format!(
                "jack {at:.0} mm out, {speed:+.0} mm/s, limits {}{}",
                if s.limited() { "work" } else { "BRIDGED" },
                if r.ice > 0.0 { ", FROZEN IN" } else { "" }
            ),
            if r.ice > 0.0 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!("its motor {amps:.1} A, {turns:.0} rpm, {hot:.0} °C"),
            if amps.abs() > 15.0 { Tone::Bad } else { Tone::Plain },
        ),
        (
            match (whole, own) {
                (true, _) => format!("the main fuse: {}", r.found.unwrap_or("blown")),
                (_, true) => format!("the jack's fuse: {}", r.found.unwrap_or("blown")),
                _ => "both fuses whole".to_owned(),
            },
            if whole || own { Tone::Bad } else { Tone::Plain },
        ),
    ]
}
