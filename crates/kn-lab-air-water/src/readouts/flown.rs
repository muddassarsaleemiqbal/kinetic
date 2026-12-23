//! What bench 2's aeroplanes in cloud read.

use kn_stress::air_water::{BlindFlight, Climb, Climber, Scan};

use super::{Line, judged, plain};

/// Bench 2's aeroplane in cloud.
pub(super) fn blind(rig: &BlindFlight) -> (String, Vec<Line>) {
    let how = match rig.scan {
        Scan::Sound => "its instruments' vacuum pump sound",
        Scan::Trusts => "its vacuum pump dead for 11 minutes, its pilot on the horizon",
        Scan::Checks => "its vacuum pump dead for 11 minutes, its pilot on the turn needle",
    };
    let title = format!("Bench 2, an aeroplane in cloud, {how} (Enter: the next)");
    let r = rig.reading();
    let deg = f64::to_degrees;
    let [nose, shows] = r.nose.map(deg);
    let [heading, gyro, compass] = r.heading.map(deg);
    let lines = vec![
        judged(
            format!("vacuum {:.1} kPa, the horizon's wheel {:.0} rev/min", 1e-3 * r.suction, r.wheel),
            r.suction > 0.0,
        ),
        judged(format!("banked {:+.0} degrees", deg(r.bank[0])), r.bank[0].abs() < 0.1),
        judged(format!("the horizon shows {:+.0} degrees", deg(r.bank[1])), (r.bank[0] - r.bank[1]).abs() < 0.1),
        plain(format!("nose {nose:+.0} degrees, shown {shows:+.0}")),
        plain(format!("heading {heading:03.0}, the gyro shows {gyro:03.0}, the compass {compass:03.0}")),
        plain(format!("turn needle {:+.1} marks, ball {:+.0} degrees", r.needle.0, deg(r.needle.1))),
        plain(format!("{:.0} m/s, {:.0} m high, {:.1} g", r.speed, r.height, r.load)),
        judged(
            format!("gone round {:+.0} degrees{}", deg(r.round), if r.down { ", FLOWN INTO THE GROUND" } else { "" }),
            !r.down,
        ),
    ];
    (title, lines)
}

/// Bench 2's aeroplane that climbs through ice.
pub(super) fn climb(rig: &Climb) -> (String, Vec<Line>) {
    let how = match rig.way {
        Climber::Heated => "its speed tube heated",
        Climber::Trusts => "its speed tube iced over, its pilot on the needle",
        Climber::Attitude => "its speed tube iced over, its pilot on the nose's attitude",
        Climber::Wings => "its wings iced for twenty minutes",
        Climber::Boots => "its wings iced for twenty minutes, their boots now on",
    };
    let r = rig.reading();
    let [speed, sound, needle] = r.speed;
    let [high, climbs] = r.height;
    let [nose, angle] = r.nose.map(f64::to_degrees);
    let mut lines = vec![
        judged(
            format!("the speed needle shows {needle:.0} m/s, a sound one would {sound:.0}"),
            (needle - sound).abs() < 3.0,
        ),
        plain(format!("{speed:.0} m/s through the air")),
        plain(format!("{high:.0} m high, climbing {climbs:+.1} m/s")),
        judged(format!("nose {nose:+.0} degrees, its wing {angle:.0} to the air"), r.stalled.is_none()),
        judged(
            format!(
                "{:.1} mm of ice on the tube's lip{}",
                1e3 * r.ice.0,
                if r.ice.1 { ", its mouth shut" } else { "" }
            ),
            !r.ice.1,
        ),
    ];
    if matches!(rig.way, Climber::Wings | Climber::Boots) {
        let [thick, pressure] = r.wings;
        lines.push(judged(
            format!("{:.1} mm of ice on the wing's edge, boots at {:.0} kPa", 1e3 * thick, 1e-3 * pressure),
            thick < 0.003,
        ));
    }
    if let Some(at) = r.stalled {
        lines.push(judged(format!("STALLED at {at:.0} m"), false));
    }
    (format!("Bench 2, an aeroplane climbing through icing cloud, {how} (Enter: the next)"), lines)
}
