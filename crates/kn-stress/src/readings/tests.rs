//! The gate's row R4: the step does not decide the answer. Each core scene stepped 240 times a second and 960, its controls as
//! often in both, read on the mean over the last of its time (decisions §1447).

use super::{Apart, Readings, run};
use crate::{Kind, build};

/// The gate's bound.
const FIVE: f64 = 0.05;

/// Scene `kind` run to `end` s and read over the last `over`, at both rates.
fn both(kind: Kind, end: f64, over: f64) -> [Readings; 2] {
    let read = |finer| run(build(kind, 1, 1).as_mut(), finer, [end, over]);
    let (coarse, fine) = rayon::join(|| read(1), || read(4));
    [coarse, fine]
}

/// How far the two stand apart, the whole scene's loads and potentials held to the bound.
fn held(kind: Kind, end: f64, over: f64) -> Apart {
    let [coarse, fine] = both(kind, end, over);
    let apart = coarse.apart(&fine);
    println!("{}: {apart:?}", kind.name());
    assert!(apart.loads < FIVE && apart.potentials < FIVE, "{}: {apart:?}", kind.name());
    apart
}

/// Every great load and potential of its own too.
fn each_held(kind: Kind, end: f64, over: f64) {
    let apart = held(kind, end, over);
    assert!(apart.load < FIVE && apart.potential < FIVE, "{}: {apart:?}", kind.name());
}

/// Scene A lifts from its fourth second on. The oil a counterbalance valve shuts in behind a winch as the pressure rings stays at
/// what it was that instant: 16.4 to 19.1 MPa at 240, 480, 960 and 1,920 Hz, with no trend. So the potentials are held as a whole.
#[test]
fn the_crane_reads_the_same_at_four_times_the_rate() {
    let apart = held(Kind::Machine, 5.0, 1.0);
    assert!(apart.load < FIVE, "{apart:?}");
}

/// Put down on its struts, it rocks as long at both: how fast its bodies go on the mean over its first second.
#[test]
fn the_crane_rocks_as_long_at_four_times_the_rate() {
    let goes = |finer: u32| {
        let mut crane = build(Kind::Machine, 1, 1);
        crane.make_finer(finer);
        let (mut sum, mut count) = (0.0, 0.0);
        for _ in 0..240 * finer {
            crane.step();
            for v in crane.readings().speeds {
                sum += v * v;
                count += 1.0;
            }
        }
        f64::sqrt(sum / count)
    };
    let (coarse, fine) = rayon::join(|| goes(1), || goes(4));
    println!("{coarse:.4} m/s at 240 steps a second, {fine:.4} at 960");
    assert!((coarse / fine - 1.0).abs() < 0.1, "{coarse:.4} m/s at 240 steps a second, {fine:.4} at 960");
}

/// Standing, their chains come to rest: while those still fall about, no two rates agree on a link.
#[test]
fn the_pickups_read_the_same_at_four_times_the_rate() {
    each_held(Kind::Pickups, 2.5, 0.25);
}

#[test]
fn the_harness_reads_the_same_at_four_times_the_rate() {
    each_held(Kind::Harness, 1.5, 0.5);
}

#[test]
fn the_grid_reads_the_same_at_four_times_the_rate() {
    each_held(Kind::Grid, 1.0, 0.25);
}

#[test]
fn the_hydraulics_read_the_same_at_four_times_the_rate() {
    each_held(Kind::Hydraulics, 4.0, 1.0);
}

/// Before its first part breaks off, at 3 s, and its edit at 2.
#[test]
fn the_road_train_reads_the_same_at_four_times_the_rate() {
    each_held(Kind::Vehicle, 1.0, 0.25);
}

/// Ten boxes high, each contact gives by the step's own softness: the top stands half a millimetre from where it does at the finer
/// step, and nothing moves.
#[test]
fn the_pile_rests_in_the_same_place_at_four_times_the_rate() {
    let [coarse, fine] = both(Kind::Pile, 0.5, 0.05);
    let off = coarse.places.iter().zip(&fine.places).map(|(a, b)| (*a - *b).length()).fold(0.0, f64::max);
    assert!(off < 1e-3, "{off}");
}

/// As a scene is made, its machines stepped once a frame while they are at ease, against the same at 960 steps a second.
fn eased_held(kind: Kind, end: f64, over: f64) -> Apart {
    let read = |finer| run(build(kind, 1, 1).as_mut(), finer, [end, over]);
    let (eased, fine) = rayon::join(|| read(0), || read(4));
    let apart = eased.apart(&fine);
    println!("{}: {apart:?}", kind.name());
    assert!(apart.loads < FIVE && apart.potentials < FIVE, "{}: {apart:?}", kind.name());
    assert!(apart.load < FIVE && apart.potential < FIVE, "{}: {apart:?}", kind.name());
    apart
}

/// The road train rolls off, its hydraulics' pumps turn up and its harness switches, all stepped once a frame (decisions
/// §1670, §1671).
#[test]
fn the_road_train_at_ease_reads_the_same_as_at_960_steps_a_second() {
    let _ = eased_held(Kind::Vehicle, 1.0, 0.25);
}
