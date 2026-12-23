//! Bench 4's disc mower on the panel.

use kn_stress::machines::mowing::{Mowing, Struck};

use super::Tone;

pub(super) fn mowing_lines(m: &Mowing) -> Vec<(String, Tone)> {
    let r = m.reading();
    let warn = |bad: bool| if bad { Tone::Bad } else { Tone::Plain };
    let [churns, cuts, throws] = r.takes;
    let state = match r.pto {
        (false, _) => "its PTO off",
        (true, false) => "its PTO taking up",
        (true, true) => "its PTO on",
    };
    let (lost, sheared) = m.bar().discs().iter().fold((0, 0), |(l, s), d| (l + d.lost, s + u32::from(d.sheared)));
    let struck = match r.struck {
        None => "no stone met yet".to_owned(),
        Some((n, Struck::Nicked)) => format!("a stone has nicked disc {}'s knife", n + 1),
        Some((n, Struck::Broken)) => format!("a stone HAS BROKEN a knife off disc {}", n + 1),
        Some((n, Struck::Sheared)) => format!("a stone HAS SHEARED disc {}'s hub", n + 1),
    };
    vec![
        (
            format!("bench 4, a disc mower, 3.2 m, on the {} rpm stub: {state}", if m.slow() { 540 } else { 1_000 }),
            Tone::Good,
        ),
        (
            format!("engine {:.0} rpm, {:.0} N·m; {:.1} km/h", r.engine.0, r.engine.1, r.ahead),
            warn(r.engine.0 < 1_700.0),
        ),
        (format!("discs {:.0} rpm, their knives {:.0} m/s", r.discs.0, r.discs.1), warn(r.pto.1 && r.discs.1 < 60.0)),
        (
            format!(
                "takes {:.0} kW: {churns:.0} churned, {cuts:.1} cutting, {throws:.0} thrown",
                churns + cuts + throws
            ),
            Tone::Plain,
        ),
        (
            format!(
                "leaves {:.0} % standing; {:.0} m² mown, {:.0} kg in its swath",
                100.0 * r.left,
                r.mown.0,
                r.mown.1
            ),
            warn(r.left > 0.05 && r.ahead > 0.0),
        ),
        (
            format!("{lost} knives gone, {sheared} hubs sheared, it shakes with {:.1} kN", r.shakes),
            warn(lost > 0 || sheared > 0),
        ),
        (struck, Tone::Plain),
    ]
}
