//! Bench 2's express on the panel.

use kn_stress::machines::express::Express;

use super::Tone;

pub(super) fn express_lines(e: &Express) -> Vec<(String, Tone)> {
    let r = e.reading();
    let (speed, asked, gone) = r.road;
    let (push, least, most) = r.push;
    let (amps, arc) = r.power;
    let (closed, on) = r.closed;
    let (old, waves) = e.under();
    let warn = |bad: bool| if bad { Tone::Bad } else { Tone::Plain };
    vec![
        (
            format!("bench 2, an express under 25 kV: {speed:.0} of {asked:.0} km/h, {gone:.1} km gone"),
            if closed && on { Tone::Good } else { Tone::Bad },
        ),
        (
            format!("{} line, its waves run at {waves:.0} km/h", if old { "an OLD slack" } else { "a new" }),
            warn(speed > 0.7 * waves),
        ),
        (
            if on || push > 1.0 {
                format!("its pantograph pushes with {push:.0} N, {least:.0} to {most:.0}")
            } else {
                "its pantograph is OFF THE WIRE".to_owned()
            },
            warn(least < 5.0),
        ),
        (format!("wire lifted {:.0} mm, {:.0} at a mast", r.lift.0, r.lift.1), warn(r.lift.1 > 100.0)),
        (
            format!("{amps:.0} A, {:.1} MW, its breaker {}", 0.025 * amps, if closed { "shut" } else { "OPEN" }),
            warn(!closed),
        ),
        (
            format!("left the wire {} times, {:.2} s; arc {arc:.1} kW", r.lost.0, r.lost.1),
            if arc > 0.1 { Tone::Busy } else { Tone::Plain },
        ),
        (
            format!("strips {:.1} mm of 22, bellows {:.1} bar", r.strips.0, r.strips.1),
            warn(r.strips.0 < 3.0 || r.strips.1 < 3.0),
        ),
    ]
}
