//! What bench 3's chart of a coast reads.

use kn_stress::air_water::{Firth, Tides};

use super::{Line, plain};

/// The chart: the tide, the moon and the streams.
pub(super) fn firth(rig: &Firth) -> (String, Vec<Line>) {
    let how = match rig.run {
        Tides::Springs => "springs after a new moon, calm",
        Tides::Neaps => "neaps after the first quarter, calm",
        Tides::Windy => "neaps, a 14 m/s wind blowing to the right",
    };
    let r = rig.reading();
    let [level, rises] = r.tide;
    let [moon, sun] = r.reach;
    let [headland, sound, bay] = r.streams;
    let hour = 24.0 * r.day.rem_euclid(1.0);
    let lines = vec![
        plain(format!("day {:.0} of 2026, {hour:02.0} h, an hour a second", r.day.floor() + 1.0)),
        plain(format!(
            "tide {level:+.2} m, {} {:.2} m an hour",
            if rises > 0.0 { "rising" } else { "falling" },
            rises.abs()
        )),
        plain(format!(
            "the moon raises {moon:.2} m either way, the sun {sun:.2}; {:.0} % of the moon lit",
            100.0 * r.lit
        )),
        plain(format!(
            "streams: {headland:.2} m/s off the headland, {sound:.2} in the sound, {bay:.2} in the bay's mouth"
        )),
        plain(format!(
            "the bay's 33 km² pours through its mouth at {:.2} m/s in midstream, slack at high and low water",
            r.mouth
        )),
    ];
    (format!("Bench 3, a chart of 24 km of coast: {how} (Enter: the next)"), lines)
}
