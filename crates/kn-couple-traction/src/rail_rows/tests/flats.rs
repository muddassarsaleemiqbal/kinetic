//! Wheel flats on the wagon (`rail.md` §3.2): ground by a locked slide to Archard's hand value, and felt again as the
//! wagon rolls and as it stands.

use kn_math::DVec3;
use kn_rail::creep::Railhead;
use kn_units::{Meters, Radians};
use libm::{pow, sqrt};

use super::climb;
use super::wagon::{BODY, R0, SET, Wagon, on, wagon};

const STEP: f64 = 1.0 / 240.0;

/// The test wagon on the flanged wheels and crowned rails of `climb`, whose crown leaves a real wheel's flat.
fn crowned(speed: f64) -> Wagon {
    on(climb::table(), (0.0, 0.0), 0.0, speed, Railhead::Dry)
}

/// Locked from 10 m/s the wagon slides to rest and grinds one flat on each wheel. The steel gone is Archard's
/// `k F s / H`, a cap `d` deep on the wheel's radius `r` along the rail and the pair's relative curvature `c` across
/// it: `V = π d² √(r / c)`, and its chord `√(8 r d)`.
#[test]
fn locked_slide_grinds_a_flat_on_each_wheel() {
    let mut w = crowned(10.0);
    w.brake(1.0e7);
    let start = w.along();
    while w.speed() > 1.5 {
        w.step();
    }
    let slid = w.along() - start;
    let load = (BODY + 2.0 * SET) * 9.806_65 / 4.0;
    let contact = w.table.at(Meters::new(0.0)).left;
    let (r, c) = (contact.radius.value(), contact.curvature);
    let volume = 4.4e-4 * load * slid / 2.75e9;
    let depth = sqrt(volume / (core::f64::consts::PI * sqrt(r / c)));
    let hand = sqrt(8.0 * r * depth);
    for set in &w.sets {
        for (flat, tread) in set.flats().into_iter().zip(&set.treads) {
            eprintln!("slid {slid:.2} m: chord {:.4} m against {hand:.4}, depth {:.6}", flat.chord.value(), depth);
            assert!((flat.chord.value() - hand).abs() < 0.05 * hand, "{flat:?} against {hand}");
            assert_eq!(tread.spots.iter().filter(|s| s.flat.chord.value() > 0.0).count(), 1, "{tread:?}");
        }
    }
}

/// A 60 mm flat on the leading wheelset's left wheel beats once a turn, at the speed the wheel strikes with where it
/// flies over it, `√(a r) L / r`, and shakes that axle's load; the wheels without one strike nothing.
#[test]
fn flat_beats_once_a_turn() {
    let (speed, chord) = (12.0, 0.06);
    let mut w = crowned(speed);
    let r = w.table.at(Meters::new(0.0)).left.radius;
    if let Some(set) = w.sets.first_mut() {
        set.flatten(&w.world, 0, Radians::new(1.0), (r, Meters::new(chord)));
    }
    let (mut beats, mut hardest, mut swing) = (0, 0.0_f64, (f64::MAX, 0.0_f64));
    let start = w.along();
    for i in 0..720 {
        w.step();
        let (Some(first), Some(last)) = (w.sets.first(), w.sets.last()) else { return };
        let blow = first.blows()[0].value();
        if blow > 0.0 {
            beats += 1;
            hardest = hardest.max(blow);
        }
        assert_eq!(first.blows()[1].value() + last.blows()[0].value() + last.blows()[1].value(), 0.0);
        if i > 240 {
            let load = first.loads()[0].value();
            swing = (swing.0.min(load), swing.1.max(load));
        }
    }
    let turns = (w.along() - start) / (2.0 * core::f64::consts::PI * r.value());
    let pressed = (BODY + 2.0 * SET) * 9.806_65 / 4.0 / (0.5 * SET);
    let hand = sqrt(pressed * r.value()) * chord / r.value();
    eprintln!("{beats} beats in {turns:.2} turns; hardest {hardest:.3} against {hand:.3} m/s; load {swing:?}");
    assert!((f64::from(beats) - turns).abs() < 1.0, "{beats} in {turns}");
    assert!((hardest / hand - 1.0).abs() < 0.3, "{hardest} against {hand}");
    assert!(swing.1 > 1.1 * swing.0, "the flat never shook the wheel: {swing:?}");
}

/// Stood on 60 mm flats on all four wheels, the wagon rolls off them only for a push of about `W L / (2 r)`, what
/// lifts it over their ends: at half that it stands, at the whole it rolls, and one with round wheels rolls at a tenth.
#[test]
fn wagon_on_its_flats_takes_a_push_to_start() {
    let chord = 0.06;
    let weight = (BODY + 2.0 * SET) * 9.806_65;
    let rise = weight * chord / (2.0 * R0);
    let pushed = |flat: bool, share: f64| {
        let mut w = crowned(0.0);
        let r = w.table.at(Meters::new(0.0)).left.radius;
        for set in &mut w.sets {
            for wheel in 0..2 {
                if flat {
                    set.flatten(&w.world, wheel, Radians::new(0.0), (r, Meters::new(chord)));
                }
            }
        }
        for i in 0..960 {
            let at = w.world.pose(w.body).map_or(DVec3::ZERO, |p| p.position);
            // Brought on over a second, so nothing swings over by its own running start.
            let force = share * rise * (f64::from(i) * STEP).min(1.0);
            w.world.apply_force(w.body, w.tangent * force, at);
            w.step();
        }
        w.along() - super::wagon::START
    };
    let (held, off, round) = (pushed(true, 0.5), pushed(true, 1.05), pushed(false, 0.1));
    eprintln!("moved {held:.5} m at half, {off:.3} at the whole; round {round:.3}; {:.0} N", pow(rise, 1.0));
    assert!(held.abs() < 0.03, "rolled {held}");
    assert!(off > 0.3, "stuck at {off}");
    assert!(round > 0.3, "round wheels stuck at {round}");
}

/// Without flats the wagon's contacts are what they were: no flat, no blow.
#[test]
fn round_wheels_have_no_flats() {
    let mut w = wagon(0.0, 10.0, Railhead::Dry);
    for _ in 0..240 {
        w.step();
    }
    for set in &w.sets {
        assert!(set.flats().iter().all(|f| f.chord.value() == 0.0));
        assert!(set.blows().iter().all(|b| b.value() == 0.0));
    }
}
