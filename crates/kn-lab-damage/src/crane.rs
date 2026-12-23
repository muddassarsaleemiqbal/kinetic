//! Bench 7's second stand, a mobile crane on its outriggers: its levers, its limiter's key, the wind and what hangs on its hook, and what it shows.

use bevy::prelude::*;
use kn_stress::machines::lifter::{Levers, Lifter, LifterReading, Load, Ruled};

/// The wind a press adds, m/s, and the most.
const GUST: (f64, f64) = (3.0, 15.0);

/// The levers held down now, and what a press of a key does. Returns the load to hang on it instead, if one was asked for.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, crane: &mut Lifter) -> Option<Load> {
    let held = |up: KeyCode, down: KeyCode| f64::from(i8::from(keys.pressed(up)) - i8::from(keys.pressed(down)));
    crane.hold(Levers {
        slew: held(KeyCode::ArrowLeft, KeyCode::ArrowRight),
        luff: held(KeyCode::ArrowUp, KeyCode::ArrowDown),
        telescope: held(KeyCode::BracketRight, KeyCode::BracketLeft),
        hoist: held(KeyCode::Equal, KeyCode::Minus),
    });
    if keys.just_pressed(KeyCode::KeyL) {
        let _ = crane.turn_key();
    }
    if keys.just_pressed(KeyCode::KeyV) {
        let now = crane.reading().wind.0;
        crane.blow(if now + GUST.0 > GUST.1 { 0.0 } else { now + GUST.0 });
    }
    if keys.just_pressed(KeyCode::KeyO) {
        let _ = crane.switch();
    }
    if keys.just_pressed(KeyCode::KeyW) {
        crane.wear_ring(10_000.0);
    }
    keys.just_pressed(KeyCode::KeyP).then(|| match crane.hung() {
        Load::Block => Load::Wall,
        Load::Wall => Load::Magnet,
        Load::Magnet => Load::Pipe,
        Load::Pipe => Load::PipeOff,
        Load::PipeOff => Load::Block,
    })
}

/// A line of the panel: its words, and whether it is bad news.
pub(crate) fn lines(crane: &Lifter) -> Vec<(String, bool)> {
    let r: LifterReading = crane.reading();
    let (angle, length, reach) = r.boom;
    let (felt, rated, ruled) = r.load;
    let by = match ruled {
        Ruled::Hook => "its hook",
        Ruled::Boom => "its boom's root",
        Ruled::Tipping => "its standing",
    };
    let (stops, overridden) = r.limiter;
    let limiter = match (overridden, stops) {
        (true, _) => "LIMITER OFF: its key is turned",
        (false, true) => "LIMITER: only boom up, boom in and hoist down",
        (false, false) if r.used >= 0.9 => "limiter: warning, 90 % and more",
        (false, false) => "limiter: free",
    };
    let (up, leans) = r.stands;
    let stands = if up == 0 { "all four pads down".to_owned() } else { format!("{up} PADS OFF THE GROUND") };
    let mut out = vec![
        (format!("Bench 7, a mobile crane with {} on its hook", crane.hung().name()), false),
        (format!("boom {angle:.0} degrees, {length:.1} m out, its head {reach:.1} m from the middle"), false),
        (
            format!("feels {felt:.1} t of the {rated:.1} it may lift there, by {by}: {:.0} %", 100.0 * r.used),
            r.used >= 0.9,
        ),
        (limiter.to_owned(), stops || overridden),
        (format!("{stands}, leaning {leans:.1} degrees"), up > 0),
        (
            format!(
                "wind {:.0} m/s, this load may be lifted in {:.1}; it hangs {:.2} m aside",
                r.wind.0, r.wind.1, r.swing
            ),
            r.wind.0 > r.wind.1,
        ),
        (
            {
                let (off, creeping, gone) = r.choke;
                if gone {
                    format!("its choker has come off the end: the sling ran {off:.1} m along it")
                } else if creeping {
                    format!("its choker is CREEPING along the load, {off:.1} m from its middle")
                } else if off > 0.0 {
                    format!("choked {off:.1} m from the load's middle; the sling lifts {:.1} t choked", r.choker)
                } else {
                    format!("its 10 t sling lifts {:.1} t choked at this angle", r.choker)
                }
            },
            r.choke.1 || r.choke.2,
        ),
        (
            {
                let (play, lash, bolts, condemned) = r.ring;
                let worn = if bolts > 0 {
                    format!(", condemned, {bolts} of its 36 bolts gone")
                } else if condemned {
                    ", past the 1.5 mm its maker condemns it at".to_owned()
                } else {
                    String::new()
                };
                format!("its slewing ring reads {play:.2} mm of play with {lash:.2} degrees of lash{worn}")
            },
            r.ring.3,
        ),
        (
            format!("rope: {:.1} kN on the winch's side of the head's sheave, {:.1} on the load's", r.rope.0, r.rope.1),
            false,
        ),
        ("held: arrows slew and boom up or down  [ ] boom in or out  - = hoist down or up".to_owned(), false),
        (
            "L limiter's key  V wind  P other load  O the magnet  W 10,000 turns on its slewing ring  Tab the forklift  R again  1-7 benches  F3 panel"
                .to_owned(),
            false,
        ),
    ];
    if let Some(m) = crane.magnet() {
        let (amps, warm) = m.coil;
        let on = if m.on { "ON" } else { "off" };
        let line = format!(
            "magnet {on}: {amps:.0} A, its coil at {warm:.0} °C, pulls {:.0} kN, {} of 3 plates off the ground",
            m.pulls, m.lifted
        );
        out.insert(4, (line, m.lifted > 0 && !m.on));
    }
    out
}
