//! Bench 7's fifth stand, a food tanker's barrel that can be sucked in: its keys and what it shows.

use bevy::prelude::*;
use kn_stress::damage::Barrel;

/// Its pump, its vent, its valve, a knock, steam and a hose.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, barrel: &mut Barrel) {
    for (key, switch) in [
        (KeyCode::KeyP, &mut barrel.pumps),
        (KeyCode::KeyV, &mut barrel.open),
        (KeyCode::KeyL, &mut barrel.valve),
        (KeyCode::KeyH, &mut barrel.hosed),
    ] {
        if keys.just_pressed(key) {
            *switch = !*switch;
        }
    }
    if keys.just_pressed(KeyCode::KeyK) {
        barrel.knock();
    }
    if keys.just_pressed(KeyCode::KeyT) {
        barrel.steam();
    }
}

/// A line of the panel: its words, and whether it is bad news.
pub(crate) fn lines(barrel: &Barrel) -> Vec<(String, bool)> {
    let r = barrel.reading();
    let is = |yes: bool, one: &'static str, other: &'static str| if yes { one } else { other };
    vec![
        ("Bench 7, a food tanker's barrel: 30 m³ in 4 mm of stainless steel".to_owned(), false),
        (
            format!(
                "{:.1} m³ of milk in it, its pump {}; its vent {}, {}",
                r.milk,
                is(barrel.pumps, "draws 1,000 L/min", "off"),
                is(barrel.open, "open", "SHUT, a bag over it"),
                is(barrel.valve, "with a vacuum valve", "no vacuum valve")
            ),
            !barrel.open && !barrel.valve,
        ),
        (
            format!(
                "{:.1} kPa in it, its wall at {:.0} °C{}",
                1e-3 * r.inside,
                r.celsius,
                is(barrel.hosed, ", hosed down", "")
            ),
            r.over.0 > 0.5 * r.folds,
        ),
        (
            if r.lost > 0.0 {
                format!("IT HAS FALLEN IN: {:.0} % of its room is gone", 100.0 * r.lost)
            } else {
                format!(
                    "{:.1} kPa more outside than in; dented {:.0} mm, it folds at {:.0}",
                    1e-3 * r.over.0,
                    1e3 * barrel.dent(),
                    1e-3 * r.folds
                )
            },
            r.lost > 0.0,
        ),
        ("P pump  V bag on the vent  L vacuum valve  K knock it  T steam it out  H hose it down".to_owned(), false),
        ("Tab a roller shutter  R again  1-7 benches  F3 panel".to_owned(), false),
    ]
}
