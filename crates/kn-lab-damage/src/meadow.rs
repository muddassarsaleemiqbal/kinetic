//! Bench 5's third station: its keys and its lines.

use bevy::prelude::*;
use kn_shell::{Haze, SMOKE, Wisp};
use kn_stress::damage::Meadow;

use crate::sim::{Lab, Rig};

/// The farthest sight the panel gives in metres: past it no smoke is noticed, and with none at all it has no end (estimate).
const CLEAR: f64 = 10_000.0;

/// Draws the smoke over it, and none over any other bench.
pub(crate) fn smoke(lab: Res<Lab>, mut haze: ResMut<Haze>) {
    haze.0.clear();
    if let Rig::Meadow(meadow) = &lab.rig {
        haze.0.extend(meadow.smoke().puffs().iter().map(|p| Wisp {
            at: p.at,
            goes: p.goes,
            wide: p.wide,
            hides: p.veil().value(),
            paint: SMOKE,
        }));
    }
}

/// The meadow's keys: light it, a wire that falls into it (`V`, on a line with a fast earth protection), a grinder at its edge, the pickup's engine, the wind, a soaked strip; and what to build it again with, if
/// that was asked for: a damp day for a dry one or the other way, and spruces along its road or none.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, meadow: &mut Meadow) -> Option<(bool, bool)> {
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
    if keys.just_pressed(KeyCode::KeyG) {
        meadow.grinding = !meadow.grinding;
    }
    if keys.just_pressed(KeyCode::KeyE) {
        meadow.idles = !meadow.idles;
    }
    for (key, stronger) in [(KeyCode::BracketLeft, false), (KeyCode::BracketRight, true)] {
        if keys.just_pressed(key) {
            meadow.blow(stronger);
        }
    }
    let [day, trees] = [KeyCode::KeyH, KeyCode::KeyT].map(|k| keys.just_pressed(k));
    (day || trees).then(|| (meadow.damp() != day, meadow.wooded() != trees))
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
            if meadow.wooded() {
                format!("{} of 5 spruces have taken fire, their flakes started {} more fires\n", r.trees.0, r.trees.1)
            } else {
                "no trees by the road\n".to_owned()
            },
            r.trees.0 > 0,
        ),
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
                "{}; {} sparks in the air\n",
                if r.grinding { "somebody grinds a post at the edge, throwing sparks into the grass" } else { "nobody is grinding" },
                r.sparks
            ),
            r.grinding,
        ),
        (
            format!(
                "someone across the road takes {:.1} kW/m2, {:.1} at most (2.5 is pain, 10 burns in seconds); smoke along it lets {:.0} % through\n",
                r.person.0,
                r.person.1,
                100.0 * r.clear
            ),
            r.person.0 > 2.5,
        ),
        {
            let (ppm, taken, sees, warned) = r.driver;
            let sees = if sees < CLEAR { format!("{sees:.0} m through the smoke") } else { "as far as on any day".to_owned() };
            (
                format!(
                    "the driver in the cab breathes {ppm:.0} ppm CO, {taken:.2} % of their blood taken, and sees {sees}\n"
                ),
                warned,
            )
        },
        (
            "Tab bay  L light  W wire falls  V the same with fast protection  G grinder  E engine  [ ] wind  F soak a strip  H dry or damp day  T spruces  R rebuild  1-7 benches  F3 panel"
                .to_owned(),
            false,
        ),
    ]
}
