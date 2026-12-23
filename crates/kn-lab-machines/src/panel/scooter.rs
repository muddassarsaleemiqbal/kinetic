//! Bench 4's scooter on the panel.

use kn_stress::machines::scooter::Scooter;

use super::Tone;

pub(super) fn scooter_lines(s: &Scooter) -> Vec<(String, Tone)> {
    let r = s.reading();
    let (rpm, torque) = r.engine;
    let (ratio, pull, share, slips) = r.belt;
    let (celsius, worn, glazed, wet) = r.rubber;
    let (back, wheel, holds) = r.shoes;
    let parted = s.parted();
    let warn = |bad: bool| if bad { Tone::Bad } else { Tone::Plain };
    vec![
        (
            format!("bench 4, a scooter with a belt gearbox: {:.0} km/h, {:.0} m gone", 3.6 * r.road.0, r.road.1),
            if parted { Tone::Bad } else { Tone::Good },
        ),
        (format!("engine {rpm:.0} rpm, {torque:.1} N·m"), Tone::Plain),
        (
            if parted {
                "its belt HAS PARTED".to_owned()
            } else {
                format!(
                    "belt {ratio:.2} : 1, pulls {pull:.0} N, {:.0} % of its grip{}",
                    100.0 * share,
                    if slips { ", SLIPS" } else { "" }
                )
            },
            warn(parted || share > 0.95),
        ),
        (
            format!(
                "belt {celsius:.0} °C, {worn:.2} mm worn of 1.5, {:.0} % glazed{}",
                100.0 * glazed,
                if wet > 0.05 { ", WET" } else { "" }
            ),
            warn(celsius > 110.0 || worn > 1.5 || glazed > 0.1 || wet > 0.05),
        ),
        (
            format!(
                "back pulley {back:.0} rpm, wheel {wheel:.0} rpm, shoes {}",
                if holds { "hold" } else { "rub or hang" }
            ),
            Tone::Plain,
        ),
        (
            format!(
                "throttle {:.0} % open, brakes {:.0} N{}",
                100.0 * r.cables.0,
                r.cables.1,
                if r.cables.2 { ", their cable HAS PARTED" } else { "" }
            ),
            warn(r.cables.2),
        ),
        (
            format!(
                "{:.0} °C at {:.0} % humidity, its winter flap {}; {:.2} g of ice at its throttle, {:.0} % of the throat clear, its plate at {:.0} °C",
                r.day.0,
                100.0 * r.day.1,
                if r.day.2 { "open" } else { "shut" },
                r.ice.0,
                100.0 * r.ice.1,
                r.ice.2
            ),
            warn(r.ice.1 < 0.7),
        ),
    ]
}
