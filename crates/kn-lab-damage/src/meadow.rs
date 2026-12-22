//! Bench 5's third station: its keys and its lines.

use bevy::prelude::*;
use kn_stress::damage::Meadow;

/// The meadow's keys: light it, a wire that falls into it (`V`, on a line with a fast earth protection), the pickup's engine, the wind, a soaked strip; and whether a damp day was asked for in place of a dry one, or the other way.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, meadow: &mut Meadow) -> bool {
    if keys.just_pressed(KeyCode::KeyL) {
        meadow.light();
    }
    if keys.just_pressed(KeyCode::KeyF) {
        meadow.soak();
    }
    for (key, fast) in [(KeyCode::KeyW, false), (KeyCode::KeyV, true)] {
        if keys.just_pressed(key) {
            meadow.drop_wire(fast);
        }
    }
    if keys.just_pressed(KeyCode::KeyE) {
        meadow.idles = !meadow.idles;
    }
    for (key, stronger) in [(KeyCode::BracketLeft, false), (KeyCode::BracketRight, true)] {
        if keys.just_pressed(key) {
            meadow.blow(stronger);
        }
    }
    keys.just_pressed(KeyCode::KeyH)
}

/// Its lines, and whether each is bad news.
pub(crate) fn lines(meadow: &Meadow) -> Vec<(String, bool)> {
    let r = meadow.reading();
    let (front, flames, burnt) = r.front;
    let day = if meadow.damp() { "a damp day" } else { "a dry day" };
    let past = match r.past {
        (_, true) => "over the road",
        (true, _) => "over the track, not over the road",
        _ => "not over the track",
    };
    vec![
        (
            format!(
                "Bench 5, meadow: tall grass on {day}, {:.0} % of water in it, {:.0} s, wind {:+.0} m/s\n",
                100.0 * r.moisture,
                r.time,
                r.wind
            ),
            false,
        ),
        (format!("fire {:.0} m along, flames up to {flames:.1} m, {:.0} MW, {past}\n", front, r.heat), r.past.1),
        (format!("{:.0} % of the grass burnt; {} of the pickup's 4 tyres burn\n", 100.0 * burnt, r.tyres), r.tyres > 0),
        (
            format!(
                "wire {}; the pickup's engine {}\n",
                match r.wire {
                    (false, _) => "up",
                    (_, true) => "down, 12 A to earth",
                    _ => "down and cut off in 50 ms",
                },
                if r.idles { "idles, its exhaust at 450 C in the grass" } else { "is off" }
            ),
            r.wire.1 || r.idles,
        ),
        (
            format!(
                "someone across the road takes {:.1} kW/m2, {:.1} at most (2.5 is pain, 10 burns in seconds)\n",
                r.person.0, r.person.1
            ),
            r.person.0 > 2.5,
        ),
        (
            "Tab bay  L light  W wire falls  V the same with fast protection  E engine  [ ] wind  F soak a strip  H dry or damp day  R rebuild  1-7 benches  F3 panel"
                .to_owned(),
            false,
        ),
    ]
}
