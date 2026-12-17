//! TR-05 (`tracks.md` §8), the analytic tier: a well tensioned track holds a turn on a 25° side slope and a slack one
//! comes off within a metre of travel; Nadal's limit and the wrap load by hand.

use core::f64::consts::PI;

use kn_units::{Meters, MetersPerSecond, Newtons, NewtonsPerMeter, Radians, Seconds};

use super::*;
use crate::running::sag;

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

/// A deep steel idler flange: 60° (`tracks.md` §6.1 gives 55–65°), 40 mm high, and steel on steel between greased
/// (0.1) and dry (0.6) at 0.3.
fn steel() -> Guide {
    Guide { angle: Radians::new(PI / 3.0), height: Meters::new(0.04), friction: 0.3 }
}

/// The tension that sags a 1.2 m span of a 2450 N/m chain by `sag`: `w l² / (8 δ)`.
fn tension_at(sag_mm: f64) -> Newtons {
    Newtons::new(2450.0 * 1.2 * 1.2 / (8.0 * sag_mm / 1000.0))
}

#[test]
fn nadal_and_the_wrap_load_follow_their_closed_forms() {
    // A half turn presses with 2T; a quarter with 2T sin 45°.
    assert!(close(wrap_load(Newtons::new(1000.0), Radians::new(PI)).value(), 2000.0, 1e-12));
    let quarter = wrap_load(Newtons::new(1000.0), Radians::new(PI / 2.0)).value();
    assert!(close(quarter, 2000.0 * libm::sin(PI / 4.0), 1e-12));
    // Nadal by hand at 60°, μ 0.3: (√3 − 0.3) / (1 + 0.3 √3) = 0.942 377.
    let held = held_on(Newtons::new(1000.0), Radians::new(PI / 3.0), 0.3).value();
    assert!(close(held, 942.377_233, 1e-8), "{held}");
    // A flange no steeper than the friction angle holds nothing, and no tension holds nothing.
    assert!(held_on(Newtons::new(1000.0), Radians::new(libm::atan(0.3)), 0.3).value().abs() < 1e-9);
    assert!(held_on(Newtons::new(0.0), Radians::new(PI / 3.0), 0.3).value().abs() < 1e-12);
    // A rubber track's 40° guide lug holds less than half what a 60° steel flange does at the same tension:
    // (tan 40° − 0.3) / (1 + 0.3 tan 40°) / 0.942 377 = 0.457, the design's "about half".
    let rubber = held_on(Newtons::new(1000.0), Radians::new(40.0 * PI / 180.0), 0.3).value();
    assert!(close(rubber / held, 0.457, 2e-3), "{}", rubber / held);
    // The flange's reach across: h / tan δ.
    assert!(close(steel().reach().value(), 0.04 / libm::sqrt(3.0), 1e-12));
}

/// A 200 kN excavator turning on a 25° side slope: each side carries 100 kN cos 25°; the end three of its 18 shoes on
/// the ground (3.45 m of 0.19 m links) carry 3 × 0.19 / 3.45 of it, and their sideways load in the turn is the turning
/// friction μ_t 0.897 (TR-03's loam) times that: 13.4 kN.
fn end_load() -> Newtons {
    let normal = 100_000.0 * libm::cos(25.0 * PI / 180.0) * 3.0 * 0.19 / 3.45;
    Newtons::new(0.897 * normal)
}

/// Turns at 0.3 rad/s with the belt at 0.36 m/s: the run's end, held by the ground, slides across the idler at the
/// frame's own sideways speed there, ω L/2 = 0.3 × 1.725 m/s. Returns the belt travel at which the track came off.
fn turn(tension: Newtons, distance: f64) -> Option<f64> {
    let guide = steel();
    let held = held_on(wrap_load(tension, Radians::new(PI)), guide.angle, guide.friction);
    let slide = MetersPerSecond::new(0.3 * 1.725);
    let h = Seconds::new(1.0 / 240.0);
    let mut climb = Climb::seated();
    let mut travel = 0.0;
    while travel < distance {
        climb = climb.step(&guide, (end_load(), held), slide, h);
        travel += 0.36 * h.value();
        if climb.derailed() {
            return Some(travel);
        }
    }
    None
}

#[test]
fn a_tensioned_track_holds_the_slope_turn_and_a_slack_one_comes_off() {
    // The sags check against the running gear's own catenary.
    let weight = NewtonsPerMeter::new(2450.0);
    assert!(close(sag(weight, Meters::new(1.2), tension_at(45.0)).value(), 0.045, 1e-12));
    // 45 mm: T 9.8 kN, the idler pressed with 19.6 kN, held to 18.5 kN against 13.4 kN: it never comes off.
    let tight = tension_at(45.0);
    assert!(close(tight.value(), 9800.0, 1e-12));
    assert!(turn(tight, 20.0).is_none());
    // 130 mm: T 3.39 kN, held to 6.39 kN: off as soon as the end has slid the flange's 23 mm reach, after 16 mm of
    // belt travel, well within the metre.
    let off = turn(tension_at(130.0), 1.0);
    let Some(travel) = off else { panic!("the slack track stayed on") };
    let expected = steel().reach().value() / (0.3 * 1.725) * 0.36;
    assert!((travel - expected).abs() <= 0.36 / 240.0 + 1e-12, "{travel} vs {expected}");
}

#[test]
fn a_brief_knock_puts_the_link_back_and_off_stays_off() {
    let guide = steel();
    let h = Seconds::new(1.0 / 240.0);
    let slide = MetersPerSecond::new(0.5);
    let held = Newtons::new(1000.0);
    // Pushed past the limit for 0.02 s: up 10 mm of the 23 mm reach, then drawn back to the tread.
    let mut climb = Climb::seated();
    let mut t = 0.0;
    while t < 0.02 - 1e-12 {
        climb = climb.step(&guide, (Newtons::new(2000.0), held), slide, h);
        t += h.value();
    }
    assert!(!climb.derailed());
    for _ in 0..240 {
        climb = climb.step(&guide, (Newtons::new(500.0), held), slide, h);
    }
    assert_eq!(climb, Climb::seated());
    // Off is off, whatever the load does next.
    assert!(Climb::Off.step(&guide, (Newtons::new(0.0), held), slide, h).derailed());
}
