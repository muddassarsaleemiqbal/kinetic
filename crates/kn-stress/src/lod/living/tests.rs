//! L1 at half its density: the player's drive, against the same town with nobody in it.

use super::{LivingSize, LivingTown};
use crate::save::{Whole, go_on};

/// Five streets of a hundred cars, and a thousand beyond.
const SMALL: LivingSize = LivingSize { streets: 1, each: 100, beyond: 1_000 };

/// Nine seconds of the player's drive at 40 m/s: cars come near through every tier and go far again, none moves or changes
/// speed as it does, none meets another, and the town runs as far on as much fuel as its twin where every car stays
/// statistical.
#[test]
fn cars_come_and_go_through_every_tier_as_the_player_drives() {
    let mut town = LivingTown::sized(SMALL, 2).unwrap();
    let mut twin = LivingTown::sized(SMALL, 0).unwrap().unseen();
    let ([_, full], _) = town.books();
    let mut most = [0; 4];
    for _ in 0..9 * 240 {
        town.step();
        twin.step();
        for (m, n) in most.iter_mut().zip(town.reading().tiers) {
            *m = n.max(*m);
        }
        assert_eq!(town.faults(), 0, "{:?}", town.reading());
    }
    let (r, ([gone, left], room)) = (town.reading(), town.books());
    let ([far, kept], _) = twin.books();
    assert!(most[0] >= 3 && most[1] >= 5 && most[2] >= 15, "{most:?} cars at each tier");
    assert!(r.finer.iter().chain(&r.coarser).all(|&n| n > 0), "{r:?}");
    assert!(r.jump.place < 1e-9 && r.jump.speed < 5e-3, "a change moved a car by {:?}", r.jump);
    assert!(room > 5.0, "{room} m between two cars");
    assert!((gone / far - 1.0).abs() < 2e-3, "{gone} m run against {far}");
    let burnt = [full - left, full - kept];
    assert!((burnt[0] / burnt[1] - 1.0).abs() < 0.015, "burnt {burnt:?} kg");
}

/// The town goes the same way to the bit whatever threads step it and build for it.
#[test]
fn a_town_is_the_same_on_one_thread_and_on_four() {
    let hashes = [(1, 0), (4, 2)].map(|(threads, builders)| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut town = LivingTown::sized(LivingSize { beyond: 200, ..SMALL }, builders).unwrap();
            for _ in 0..240 {
                town.step();
            }
            assert!(town.reading().tiers[0] > 0, "{:?}", town.reading());
            town.hash()
        })
    });
    assert_eq!(hashes[0], hashes[1]);
}

/// Saved half a second in, engines being run up and cars built, and read back into a town never stepped, it goes on bit
/// for bit.
#[test]
fn a_living_town_goes_on_bit_for_bit_from_a_save() {
    let build = || LivingTown::sized(LivingSize { beyond: 200, ..SMALL }, 1).unwrap();
    let r = go_on(build(), build(), 31, 30).unwrap();
    assert_eq!(r.after[0], r.after[1]);
}

/// A west wind of 15 m/s over the town: the statistical cars of the streets going east burn less than those of the streets going west, which meet it, and the ones across it more than in still air. The cars near by are
/// pushed as their books say, so they run on beside the rest.
#[test]
fn a_wind_blows_along_some_streets_and_against_others() {
    let burnt = |wind: f64| {
        let mut town = LivingTown::sized(LivingSize { beyond: 200, ..SMALL }, 2).unwrap();
        town.blow((wind, 0.0));
        let fuel = |t: &LivingTown, east: bool| -> f64 {
            let of = |s: &&super::streets::Street| s.way().1.abs() < 0.5 && (s.way().0 > 0.0) == east;
            let streets: Vec<_> = t.streets.iter().filter(of).collect();
            let all: f64 = streets.iter().flat_map(|s| s.traffic.agents()).map(|a| a.fuel.value()).sum();
            all / super::streets::count(streets.len())
        };
        let before = [true, false].map(|e| fuel(&town, e));
        (0..5 * 240).for_each(|_| town.step());
        assert_eq!(town.faults(), 0, "{:?}", town.reading());
        let after = [true, false].map(|e| fuel(&town, e));
        [before[0] - after[0], before[1] - after[1]]
    };
    let (still, windy) = (burnt(0.0), burnt(15.0));
    println!("east and west: {still:.4?} kg a street in still air, {windy:.4?} in the wind");
    assert!(windy[0] < 0.97 * still[0] && windy[1] > 1.03 * still[1], "{still:?} {windy:?}");
}
