//! Bench 7's sixth stand, a roller shutter on its springs: its keys and what it shows.

use bevy::prelude::*;
use kn_stress::damage::{Shutter, Worked};

/// The wind that `V` gives it in turn, m/s.
const WINDS: [f64; 4] = [0.0, 12.0, 22.0, 40.0];

/// Its lever, who works it, and what may break. Says what its last key did, if that wants words.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, door: &mut Shutter) -> Option<&'static str> {
    let held = f64::from(i8::from(keys.pressed(KeyCode::ArrowUp)) - i8::from(keys.pressed(KeyCode::ArrowDown)));
    let pressed = keys.any_just_pressed([KeyCode::ArrowUp, KeyCode::ArrowDown]);
    let released = keys.any_just_released([KeyCode::ArrowUp, KeyCode::ArrowDown]);
    // A motor's button is pressed once and its door runs on; arms work while they work.
    match door.worked {
        Worked::Motor if pressed => door.lever = if door.lever == held { 0.0 } else { held },
        Worked::Hand if pressed || released => door.lever = held,
        _ => {}
    }
    for (key, switch) in
        [(KeyCode::KeyC, &mut door.catch), (KeyCode::KeyL, &mut door.edge), (KeyCode::KeyP, &mut door.under)]
    {
        if keys.just_pressed(key) {
            *switch = !*switch;
        }
    }
    if keys.just_pressed(KeyCode::KeyH) {
        door.worked = if door.worked == Worked::Motor { Worked::Hand } else { Worked::Motor };
        door.lever = 0.0;
    }
    if keys.just_pressed(KeyCode::KeyK) {
        door.snap();
    }
    if keys.just_pressed(KeyCode::KeyT) {
        let breaks = door.half_year();
        return Some(if breaks { "half a year on, and ONE OF ITS SPRINGS HAS BROKEN" } else { "half a year on" });
    }
    if keys.just_pressed(KeyCode::KeyV) {
        let k = WINDS.iter().position(|w| (w - door.wind).abs() < 0.5).unwrap_or(0);
        door.wind = WINDS.get((k + 1) % WINDS.len()).copied().unwrap_or(0.0);
    }
    if keys.just_pressed(KeyCode::KeyQ) {
        door.mend();
        return Some("new springs, a new catch");
    }
    None
}

/// A line of the panel: its words, and whether it is bad news.
pub(crate) fn lines(door: &Shutter, note: Option<&str>) -> Vec<(String, bool)> {
    let r = door.reading();
    let is = |yes: bool, one: &'static str, other: &'static str| if yes { one } else { other };
    let (high, speed) = r.edge;
    vec![
        ("Bench 7, a roller shutter of steel laths, 4 m wide and 3.8 m high".to_owned(), false),
        (
            format!(
                "worked {}, {high:.2} m up, going {speed:+.2} m/s",
                is(door.worked == Worked::Motor, "by its motor", "by hand")
            ),
            speed < -0.6,
        ),
        (
            format!(
                "{:.0} N of it hang, its {} lift with {:.0}, {} with {:.0} ({:.0} %)",
                r.hangs,
                is(door.springs == 2, "two springs", is(door.springs == 1, "ONE SPRING LEFT", "NO SPRINGS LEFT")),
                r.lifts,
                is(door.worked == Worked::Motor, "the motor", "the arms"),
                r.pulls.0,
                100.0 * r.pulls.1
            ),
            door.springs < 2,
        ),
        (
            if r.caught {
                "ITS CATCH HAS CAUGHT IT: Q puts it right".to_owned()
            } else if r.struck > 1.0 {
                format!("IT CAME DOWN AT {:.1} m/s", r.struck)
            } else {
                format!(
                    "{}, {} switch in its edge{}",
                    is(door.catch, "a catch for a broken spring", "NO CATCH"),
                    is(door.edge, "a", "NO"),
                    if r.presses.1 > 0.0 { format!("; it pressed with {:.0} N at the most", r.presses.1) } else { String::new() }
                )
            },
            r.caught || r.struck > 1.0 || r.presses.1 > 400.0,
        ),
        (
            if r.blown.0 {
                format!("THE WIND HAS IT OUT OF ITS GUIDES, {:.0} m/s", door.wind)
            } else {
                format!("wind {:.0} m/s bends it {:.0} mm; its springs {:.0} % worn", door.wind, 1e3 * r.blown.1, 100.0 * r.worn)
            },
            r.blown.0,
        ),
        (note.unwrap_or("").to_owned(), note.is_some_and(|n| n.contains("BROKEN"))),
        (
            "Up Down work it  H by hand or motor  P something under it  L its edge's switch  C its catch  K break a spring".to_owned(),
            false,
        ),
        ("T half a year  V the wind  Q mend it  Tab an air hose  R again  1-7 benches  F3 panel".to_owned(), false),
    ]
}
