//! The wagon on rails that keep their film (`rail.md` §3.1): it stops where the friction of what lies there stops it, its
//! second axle finds better rail than its first, and sand gets it stopped.

use kn_rail::creep::{Adhesion, Railhead};
use kn_rail_network::{EdgeId, Film};
use kn_units::{Kilograms, KilogramsPerSecond, Meters, Seconds};

use super::wagon::{BODY, SET, Wagon, wagon};
use crate::Sander;

const STEP: f64 = 1.0 / 240.0;
const EDGE: EdgeId = EdgeId(0);

/// The wagon at `speed` on dry rails, by its caller's word, whose network keeps heads under `film`.
fn on_film(speed: f64, film: Film) -> Wagon {
    let mut w = wagon(0.0, speed, Railhead::Dry);
    assert!(w.network.keep_heads(EDGE));
    w.network.heads_mut(EDGE).unwrap().lay(Meters::new(0.0), Meters::new(2_000.0), |_, f| *f = film);
    w
}

fn film(w: &Wagon, station: f64) -> Film {
    w.network.heads(EDGE).unwrap().at(Meters::new(station))
}

fn step(w: &mut Wagon, sander: &mut Sander) {
    w.step();
    let mut network = std::mem::take(&mut w.network);
    for s in &mut w.sets {
        s.wear_track(&mut network);
    }
    sander.step(&mut network, (&w.sets[0], true), Seconds::new(STEP));
    w.network = network;
}

/// How far the wagon runs from 10 m/s with its wheels locked, and the sand it used.
fn stop(film: Film, open: bool) -> (f64, f64) {
    let mut w = on_film(10.0, film);
    w.brake(1.0e7);
    let mut sander = Sander { sand: Kilograms::new(50.0), rate: KilogramsPerSecond::new(1.0 / 60.0), open };
    let start = w.along();
    while w.speed() > 0.2 {
        step(&mut w, &mut sander);
    }
    (w.along() - start, 50.0 - sander.sand.value())
}

/// A covered head's friction runs from dry rail's to the film's own, and sand counts only on what is covered.
#[test]
fn a_films_friction_lies_between_its_rails() {
    assert_eq!(Adhesion::over(0.0, 0.0, 0.0), Railhead::Dry.adhesion());
    assert_eq!(Adhesion::over(0.0, 0.0, 1.0), Railhead::Dry.adhesion());
    assert_eq!(Adhesion::over(1.0, 0.0, 0.0), Railhead::Wet.adhesion());
    assert_eq!(Adhesion::over(1.0, 1.0, 0.0), Railhead::Leaves.adhesion());
    assert_eq!(Adhesion::over(1.0, 1.0, 1.0), Railhead::Sanded.adhesion());
    let half = Adhesion::over(0.5, 0.0, 0.0).friction;
    assert!((half - 0.425).abs() < 1e-12, "{half}");
}

/// Leaves run a locked wagon on for hundreds of metres; sand from two nozzles at a kilogram a minute before the leading
/// axle stops it in well under half of that, and uses what two nozzles blow in the time.
#[test]
fn sand_stops_a_wagon_on_leaves() {
    let leaves = Film { water: 1.0, leaves: 1.0, sand: 0.0 };
    let (dry, _) = stop(Film::default(), false);
    let (slid, none) = stop(leaves, false);
    let (sanded, used) = stop(leaves, true);
    eprintln!("dry {dry:.1} m, leaves {slid:.1} m, sanded {sanded:.1} m with {used:.2} kg");
    assert_eq!(none, 0.0);
    assert!(slid > 4.0 * dry && sanded < 0.5 * slid && sanded > dry, "{dry} {slid} {sanded}");
    assert!(used > 0.1 && used < 2.0, "{used}");
}

/// Each axle that rolls over a wet head takes a twentieth of its water, so the wagon's second finds 95 % of what the
/// first did, and what both leave behind them is 0.95² of it.
#[test]
fn each_axle_leaves_better_rail_behind_it() {
    let mut w = on_film(20.0, Film { water: 1.0, ..Film::default() });
    let mut shut = Sander { sand: Kilograms::new(0.0), rate: KilogramsPerSecond::new(0.0), open: true };
    for _ in 0..240 {
        step(&mut w, &mut shut);
    }
    // Past where it started, a stretch it has wholly rolled over; the one between its axles; and ahead of it.
    let at = w.along();
    let (behind, between, ahead) = (film(&w, at - 8.0).water, film(&w, at).water, film(&w, at + 10.0).water);
    eprintln!("behind {behind:.4}, between {between:.4}, ahead {ahead:.4}");
    assert!((between - 0.95).abs() < 0.003 && (behind - 0.9025).abs() < 0.005, "{between}, {behind}");
    assert_eq!(ahead, 1.0);
    assert!((w.load() / ((BODY + 2.0 * SET) * 9.806_65) - 1.0).abs() < 0.05);
}
