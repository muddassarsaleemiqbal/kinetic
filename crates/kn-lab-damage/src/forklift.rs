//! Bench 7's third stand, a forklift with a crate on its forks: its levers and pedal, what lies on it, and what it shows.

use bevy::prelude::*;
use kn_stress::machines::forklift::{Drives, Forklift, Freight};

/// What `P` puts on its forks in turn: what it is rated for; the same on a wet pallet; too much.
pub(crate) const FREIGHTS: [(&str, Freight); 3] = [
    ("2.5 t, what it is rated for", Freight { mass: 2_475.0, out: 0.62, grips: 1.0 }),
    ("1 t on a wet pallet", Freight { mass: 1_000.0, out: 0.62, grips: 0.4 }),
    ("4.8 t, more than it balances", Freight { mass: 4_775.0, out: 0.62, grips: 1.0 }),
];

/// The levers and the pedal held down now. Says whether another load was asked for.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, truck: &mut Forklift) -> bool {
    let held = |up: KeyCode, down: KeyCode| f64::from(i8::from(keys.pressed(up)) - i8::from(keys.pressed(down)));
    truck.hold(Drives {
        go: held(KeyCode::ArrowUp, KeyCode::ArrowDown),
        tilt: held(KeyCode::BracketLeft, KeyCode::BracketRight),
        lift: held(KeyCode::Equal, KeyCode::Minus),
        brake: keys.pressed(KeyCode::KeyB),
    });
    keys.just_pressed(KeyCode::KeyP)
}

/// A line of the panel: its words, and whether it is bad news.
pub(crate) fn lines(truck: &Forklift, freight: usize) -> Vec<(String, bool)> {
    let r = truck.reading();
    let (leans, high) = r.mast;
    let (stress, share) = r.forks;
    let (slid, on) = r.load;
    let load = match (on, slid.abs() > 0.02) {
        (false, _) => "ITS LOAD HAS GONE OFF".to_owned(),
        (true, true) => format!("its load has slid {:.0} cm", 100.0 * slid),
        (true, false) => "its load lies where it was put".to_owned(),
    };
    vec![
        (format!("Bench 7, a 2.5 t forklift with {}", FREIGHTS.get(freight).map_or("nothing", |f| f.0)), false),
        (format!("{:.1} km/h, its mast {leans:.1} degrees back, its forks {high:.2} m up", 3.6 * r.speed), false),
        (load, !on || slid.abs() > 0.02),
        (
            format!("the forks' heels at {stress:.0} MPa, {:.0} % of what bends them for good", 100.0 * share),
            share > 0.8,
        ),
        if r.up > 0.01 {
            (format!("ITS BACK WHEELS ARE {:.0} cm OFF THE FLOOR", 100.0 * r.up), true)
        } else {
            ("its back wheels are down".to_owned(), false)
        },
        ("held: up down drives  [ ] tilts back or ahead  - = forks down or up  B brakes".to_owned(), false),
        ("P other load  Tab a telehandler  R again  1-7 benches  F3 panel".to_owned(), false),
    ]
}
