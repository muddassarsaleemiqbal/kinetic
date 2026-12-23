//! Bench 7's seventh stand, an air hose that comes apart: its keys and what it shows.

use bevy::prelude::*;
use kn_stress::machines::whip::Whip;

/// The turns that `H` lays the hose with, one after the other.
const ROLLED: [f64; 3] = [0.0, 1.5, 3.0];

/// The breaker, the compressor's valve, the claws and what keeps them. Says whether the hose is to be laid anew, with its sling or without.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, hose: &mut Whip) -> Option<bool> {
    for (key, switch) in [
        (KeyCode::KeyB, &mut hose.trigger),
        (KeyCode::KeyV, &mut hose.open),
        (KeyCode::KeyP, &mut hose.pinned),
        (KeyCode::KeyL, &mut hose.fused),
    ] {
        if keys.just_pressed(key) {
            *switch = !*switch;
        }
    }
    if keys.just_pressed(KeyCode::KeyH) {
        let k = ROLLED.iter().position(|r| (r - hose.rolled).abs() < 0.1).unwrap_or(0);
        hose.rolled = ROLLED.get((k + 1) % ROLLED.len()).copied().unwrap_or(0.0);
    }
    if keys.just_pressed(KeyCode::KeyK) {
        hose.knock();
    }
    let slung = hose.sling().is_some();
    if keys.just_pressed(KeyCode::KeyG) { Some(!slung) } else { keys.just_pressed(KeyCode::KeyQ).then_some(slung) }
}

/// A line of the panel: its words, and whether it is bad news.
pub(crate) fn lines(hose: &Whip) -> Vec<(String, bool)> {
    let r = hose.reading();
    let is = |yes: bool, one: &'static str, other: &'static str| if yes { one } else { other };
    let (back, twist, holds) = r.claws;
    vec![
        ("Bench 7, a paving breaker on 7 m of 19 mm air hose".to_owned(), false),
        (
            format!(
                "{:.1} bar at the compressor, {:.1} at the hose's end; it passes {:.1} m\u{b3}/min",
                r.bar[0], r.bar[1], r.passes
            ),
            r.passes > 6.0,
        ),
        (
            if r.apart {
                "ITS COUPLING HAS COME APART: Q lays another".to_owned()
            } else {
                format!(
                    "its claws have come {:.0} of 90 degrees back; {twist:.1} N\u{b7}m twist them and {holds:.1} hold{}",
                    back.to_degrees(),
                    is(hose.pinned, ", pinned", "")
                )
            },
            r.apart || back > 0.3,
        ),
        (
            if r.apart {
                format!(
                    "the air leaves at {:.0} m/s and pushes with {:.0} N; the claw goes at {:.0} m/s, at its most {:.0} with {:.0} J",
                    r.mouth.1, r.mouth.0, r.mouth.2, r.fastest.0, r.fastest.1
                )
            } else {
                format!("the hose was laid with {:.1} turns in it", hose.rolled)
            },
            r.mouth.2 > 3.0,
        ),
        (
            format!(
                "{}, {}; {} of the cans lie",
                is(hose.fused, is(r.fuse, "its air fuse HAS SHUT", "an air fuse at the compressor"), "no air fuse"),
                match (hose.sling().is_some(), r.sling.1) {
                    (true, false) => format!("a sling that holds {:.0} N", r.sling.0),
                    (true, true) => "ITS SLING HAS PARTED".to_owned(),
                    _ => "no sling".to_owned(),
                },
                r.down
            ),
            r.sling.1 || r.down > 0,
        ),
        (
            format!(
                "B breaker {}  V valve {}  H turns in the hose  P pin the claws  K knock them round  L fuse  G sling",
                is(hose.trigger, "on", "off"),
                is(hose.open, "open", "shut")
            ),
            false,
        ),
        ("Q lay it anew  Tab a power pole  R again  1-7 benches  F3 panel".to_owned(), false),
    ]
}
