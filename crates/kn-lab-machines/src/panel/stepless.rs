//! Bench 4's stepless tractor box on the panel.

use kn_stress::machines::hydro::split::SplitRig;

use super::Tone;

/// The tractor's speed for an output's, km/h for each rev/min: 0.9 m wheels behind 45:1.
const ROAD: f64 = 0.9 / 45.0 * core::f64::consts::PI / 30.0 * 3.6;

pub(super) fn stepless_lines(s: &SplitRig) -> Vec<(String, Tone)> {
    let r = s.reading();
    let (given, out) = r.power;
    let ranges = match r.range {
        (_, true) => "both ranges' packs hold".to_owned(),
        (n, _) => format!("range {n}, its pack {}", if r.holds { "holds" } else { "SLIPS" }),
    };
    let way = if r.leg > 0.0 { "through its oil to the sun" } else { "round from the sun through its oil" };
    vec![
        ("bench 4, a tractor's stepless box: gears and oil side by side".to_owned(), Tone::Good),
        (
            format!(
                "engine {:.0} rpm; output {:.0} rpm, {:.1} km/h on the road; the lever asks {:.2}, it runs {:.2}",
                r.engine,
                r.ratio * r.engine,
                r.ratio * r.engine * ROAD,
                s.asked(),
                r.ratio
            ),
            Tone::Plain,
        ),
        (ranges, if r.range.1 || !r.holds { Tone::Busy } else { Tone::Good }),
        (
            format!("pump swung to {:+.0} %; {:.0} kW go {way}", 100.0 * r.stroke, 1e-3 * r.leg.abs()),
            if r.leg.abs() < 1e3 { Tone::Good } else { Tone::Plain },
        ),
        (
            format!(
                "load {:.0} N m; {:.0} kW in, {:.0} out: it keeps {:.0} %; {:.1} kW warm its oil",
                s.load(),
                1e-3 * given,
                1e-3 * out,
                if given > 1e3 { 100.0 * (out / given).clamp(0.0, 1.0) } else { 0.0 },
                1e-3 * r.heat
            ),
            Tone::Plain,
        ),
    ]
}
