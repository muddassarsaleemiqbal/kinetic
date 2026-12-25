//! Bench 7's eighth stand, a truck into a power pole: its keys and what it shows.

use bevy::prelude::*;
use kn_stress::damage::{Footing, PoleCrash, Wreckers};

/// The speeds that `V` gives the truck, km/h.
const SPEEDS: [f64; 4] = [60.0, 90.0, 4.0, 30.0];
/// How fast the person walks, m/s.
const WALKS: f64 = 1.2;
/// How sound `H` has its wires.
const SOUND: [f64; 2] = [0.35, 1.0];

/// The one of `all` after the one that `now` is.
fn after<T: Copy, const N: usize>(all: [T; N], now: impl Fn(&T) -> bool) -> Option<T> {
    let k = all.iter().position(now).unwrap_or(N - 1);
    all.get((k + 1) % N).copied()
}

/// The person's way in the `dt` seconds since the last picture, and what the next truck finds. Says how it is to be set up anew, if it is.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, dt: f64, crash: &mut PoleCrash) -> Option<Wreckers> {
    let goes = f64::from(i8::from(keys.pressed(KeyCode::ArrowUp)) - i8::from(keys.pressed(KeyCode::ArrowDown)));
    crash.walk(goes * WALKS * dt);
    if keys.just_pressed(KeyCode::KeyP) {
        crash.shuffles = !crash.shuffles;
    }
    let now = crash.set();
    if keys.just_pressed(KeyCode::KeyV) {
        after(SPEEDS, |v| (v - now.speed).abs() < 1.0).map(|speed| Wreckers { speed, ..now })
    } else if keys.just_pressed(KeyCode::KeyG) {
        after([Footing::Wet, Footing::Dry, Footing::Road], |g| *g == now.ground)
            .map(|ground| Wreckers { ground, ..now })
    } else if keys.just_pressed(KeyCode::KeyH) {
        after(SOUND, |s| (s - now.sound).abs() < 0.1).map(|sound| Wreckers { sound, ..now })
    } else {
        keys.just_pressed(KeyCode::KeyQ).then_some(now)
    }
}

/// A line of the panel: its words, and whether it is bad news.
pub(crate) fn lines(crash: &PoleCrash) -> Vec<(String, bool)> {
    let (r, set) = (crash.reading(), crash.set());
    let is = |yes: bool, one: &'static str, other: &'static str| if yes { one } else { other };
    let ground = match set.ground {
        Footing::Wet => "wet loam",
        Footing::Dry => "dry sand",
        Footing::Road => "asphalt",
    };
    let (away, volts, amps, fell) = r.walker;
    let [near, far] = r.parted;
    vec![
        (
            format!(
                "Bench 7, a 9 t truck at {:.0} km/h into an 11 kV pole on {ground}, its wires {}",
                set.speed,
                is(set.sound > 0.9, "new", "rusted")
            ),
            false,
        ),
        (
            format!(
                "the truck goes {:.0} km/h; the pole {}, its arm {:.1} m up",
                r.speed,
                is(r.broken, "HAS SNAPPED", "stands"),
                r.arm
            ),
            r.broken,
        ),
        (
            format!(
                "its wires pull {:.1} kN at the most; {near} parted on the live side, {far} beyond",
                1e-3 * r.pulls
            ),
            near > 0,
        ),
        (
            if r.lies > 0.0 {
                format!("{:.0} m of wire on the ground, {:.1} A into it", r.lies, r.leaks)
            } else {
                "no wire on the ground".to_owned()
            },
            r.lies > 0.0 && r.live,
        ),
        (
            format!(
                "the line is {}, tripped {} times{}",
                is(r.live, "LIVE", "dead"),
                r.trips,
                is(r.locked, ", and stays off", is(!r.live, ", and closes again by itself", ""))
            ),
            r.live && r.lies > 0.0,
        ),
        (
            if fell {
                format!("THE PERSON FELL {away:.1} m from it")
            } else {
                format!(
                    "a person {away:.1} m from it {}: {volts:.0} V between their feet, {:.1} mA",
                    is(crash.shuffles, "shuffles", "walks"),
                    1e3 * amps
                )
            },
            fell || amps > 5e-3,
        ),
        ("Up Down the person nearer or back  P shuffles  V speed  G ground  H the wires  Q again".to_owned(), false),
        ("Tab the worn yard  R again  1-7 benches  F3 panel".to_owned(), false),
    ]
}
