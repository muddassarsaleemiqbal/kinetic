//! Water at rest ([`Runoff::rest`]) against volumes counted by hand, and against the running water left to come to rest.

use super::super::*;
use super::{CELL, CHUTE, TICK, nm, real, ticks};

/// A slope of 5 % down along x, 40 cells long and `wide`, with two pits across it, cells 10 to 13 and 20 to 23, each with a level floor 30 mm
/// under the ground just past it.
fn stairs(wide: usize) -> ([usize; 2], Vec<f64>) {
    let size = [40, wide];
    let slope = |n: usize| 0.05 * (5.0 - (real(n) + 0.5) * CELL);
    let ground = (0..size[0] * size[1])
        .map(|i| match i % 40 {
            10..=13 => slope(14) - 0.03,
            20..=23 => slope(24) - 0.03,
            x => slope(x),
        })
        .collect();
    (size, ground)
}

/// 20 mm on every cell: 1 mm stays on each as its film and 19 go. The first pit takes 4 × 30 mm of the 14 × 19 from its own cells and the
/// ten over it, and spills 146; the second gets those, 6 × 19 and its own 4 × 19, and keeps 120; and 216 with the last 16 cells' 304 leave
/// over the foot, 520 a row.
#[test]
fn pits_fill_and_spill_into_the_next() {
    let (size, ground) = stairs(3);
    let mut run = Runoff::new(size, CELL, TICK, CHUTE);
    (0..120).for_each(|i| run.set_water(i, nm(0.020)));
    run.rest(&ground);
    for i in 0..120 {
        let deep = if matches!(i % 40, 10..=13 | 20..=23) { nm(0.031) } else { nm(0.001) };
        assert!(run.water(i).abs_diff(deep) <= 4, "cell {i}: {}", run.water(i));
    }
    let left = run.left().water;
    assert!(left.abs_diff(3 * 520_000_000) <= 100, "{left}");
    let stays: u64 = (0..120).map(|i| u64::from(run.water(i))).sum();
    assert_eq!(stays + left, 120 * 20_000_000);
    // At rest already, it stays.
    let before = run.clone();
    run.rest(&ground);
    assert_eq!(run, before);
}

/// Less than a pit holds lies level over its lowest ground: 12 mm·cells more than its films in a pit whose floor steps by 6 mm fill
/// the low half's two cells to 6 mm and no more; and in a box walled all round all of it does so.
#[test]
fn a_little_water_lies_level_in_the_lowest_place() {
    let ground = [0.1, 0.0, 0.0, 0.006, 0.006, 0.1, 0.1, 0.0];
    let put = |edges: Edges| {
        let mut run = Runoff::new([8, 1], CELL, TICK, edges);
        run.set_water(3, nm(0.013));
        run.rest(&ground);
        (0..8).map(|i| run.water(i)).collect::<Vec<_>>()
    };
    let mm = nm(0.001);
    assert_eq!(put(CHUTE), [0, 6 * mm, 6 * mm, mm, 0, 0, 0, 0]);
    assert_eq!(put(WALLS).iter().sum::<u32>(), 13 * mm);
}

/// The running water, a cloudburst's 20 mm on the same stairs, five minutes later: its pits stand as full as [`Runoff::rest`] has them, to 2 %.
/// Over the slopes it thins its film to less than the millimetre rested water leaves there.
#[test]
fn it_agrees_with_the_water_that_runs() {
    let (size, ground) = stairs(1);
    let soils = vec![None; 40];
    let mut run = Runoff::new(size, CELL, TICK, CHUTE);
    (0..40).for_each(|i| run.set_water(i, nm(0.020)));
    let mut rests = run.clone();
    for _ in 0..ticks(300.0) {
        let _ = run.tick(&Ground {
            heights: &ground,
            soils: &|i, _| soils[i],
            films: true,
            least: 0.0,
            kinds: &super::ROCK,
            roughness: 0.03,
            rain: &[],
        });
    }
    rests.rest(&ground);
    let deep =
        |run: &Runoff, cells: std::ops::RangeInclusive<usize>| cells.map(|i| f64::from(run.water(i))).sum::<f64>();
    for pit in [10..=13, 20..=23] {
        let (ran, rested) = (deep(&run, pit.clone()), deep(&rests, pit));
        assert!((ran / rested - 1.0).abs() < 0.02, "{ran} {rested}");
    }
}
