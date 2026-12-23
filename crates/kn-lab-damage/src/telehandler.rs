//! Bench 7's fourth stand, a telehandler with a crate on its forks: its levers, what lies on it and where it stands, and what it shows.

use bevy::prelude::*;
use kn_stress::machines::telehandler::{Levers, Site, Telehandler};

/// What `P` gives it in turn: a load and a slope across it.
pub(crate) const SITES: [(&str, Site); 3] = [
    ("2 t on level ground", Site { load: 2_000.0, slope: 0.0 }),
    ("4 t, its rating, on level ground", Site { load: 4_000.0, slope: 0.0 }),
    ("3 t across a slope of 12 degrees", Site { load: 3_000.0, slope: 12.0 }),
];

/// The levers held down now, its limiter's key and what may break. Says whether another site was asked for.
pub(crate) fn keys(keys: &ButtonInput<KeyCode>, machine: &mut Telehandler) -> bool {
    let held = |up: KeyCode, down: KeyCode| f64::from(i8::from(keys.pressed(up)) - i8::from(keys.pressed(down)));
    machine.hold(Levers {
        boom: held(KeyCode::ArrowUp, KeyCode::ArrowDown),
        reach: held(KeyCode::ArrowRight, KeyCode::ArrowLeft),
        tilt: held(KeyCode::BracketLeft, KeyCode::BracketRight),
        feet: held(KeyCode::KeyG, KeyCode::KeyH),
        sway: held(KeyCode::KeyN, KeyCode::KeyB),
        go: held(KeyCode::Equal, KeyCode::Minus),
    });
    if keys.just_pressed(KeyCode::KeyL) {
        machine.bypassed = !machine.bypassed;
    }
    if keys.just_pressed(KeyCode::KeyV) {
        machine.burst = !machine.burst;
    }
    if keys.just_pressed(KeyCode::KeyC) {
        machine.cut();
    }
    keys.just_pressed(KeyCode::KeyP)
}

/// A line of the panel: its words, and whether it is bad news.
pub(crate) fn lines(machine: &Telehandler, site: usize) -> Vec<(String, bool)> {
    let s = machine.shown();
    let [angle, out, third] = s.boom;
    let [high, ahead] = s.forks;
    let (rear, held) = s.rear;
    let limiter = match (machine.bypassed, held) {
        (true, _) => "its limiter switched off",
        (false, true) => "ITS LIMITER LETS THE BOOM ONLY UP AND IN",
        (false, false) => "its limiter is content",
    };
    vec![
        (format!("Bench 7, a 14 m telehandler with {}", SITES.get(site).map_or("nothing", |f| f.0)), false),
        (format!("its boom at {angle:.0} degrees, {out:.1} m out, {third:.1} m of it by the chains"), false),
        (
            format!(
                "its forks {high:.1} m up and {ahead:.1} m ahead, {:+.1} degrees off level{}",
                s.tilt,
                if machine.burst { ", their slave's hose BURST" } else { "" }
            ),
            s.tilt.abs() > 3.0,
        ),
        (format!("its rear axle carries {rear:.0} kN, {limiter}"), held || machine.bypassed),
        (
            if s.chains.1 {
                "its chains HAVE PARTED".to_owned()
            } else {
                format!("its chains pull {:.0} kN of 160", s.chains.0)
            },
            s.chains.1,
        ),
        (
            match (s.over, s.on) {
                (true, _) => "IT HAS GONE OVER".to_owned(),
                (false, false) => "ITS LOAD HAS GONE OFF".to_owned(),
                (false, true) => format!("its frame leans {:.1} degrees", s.leans),
            },
            s.over || !s.on,
        ),
        ("held: arrows boom up, down, in, out  [ ] tilt  G H feet  B N level it  - = drive".to_owned(), false),
        (
            "L limiter  V burst a hose  C cut the chains  P other load  Tab a tanker  R again  1-7 benches".to_owned(),
            false,
        ),
    ]
}
