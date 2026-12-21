//! The facade's checks: the sky clock against hand values, and the cadence and save against a skip, bit for bit.

use kn_units::{Meters, Seconds};
use kn_weather_synoptic::{Calendar, Ground, Settings};

use crate::world::sky_clock;
use crate::{Globe, WeatherWorld};

const SIZE: usize = 16;

fn ground() -> Vec<Ground> {
    (0..SIZE * SIZE)
        .map(|i| {
            let i = u32::try_from(i).unwrap();
            Ground { height: Meters::new(f64::from(i % 16) * 25.0), coast: Meters::new(f64::from(i / 16) * 4000.0) }
        })
        .collect()
}

fn world(seed: u64) -> WeatherWorld {
    let settings = Settings { seed, ..Settings::default() };
    WeatherWorld::new(settings, Globe::default(), SIZE, Meters::new(8000.0), ground())
}

/// The 112-day year maps 14 days and 6 hours onto day ⌊14.25 / 112 × 365.25⌋ = 46 of the real year, at 06:00:
/// 46 × 86400 + 21600 = 3 996 000 s; and the hour survives a whole number of game days.
#[test]
fn sky_clock_keeps_the_season_and_the_hour() {
    let calendar = Calendar::default();
    let clock = sky_clock(&calendar, Seconds::new(14.25 * 86_400.0));
    assert!((clock.value() - 3_996_000.0).abs() < 1e-6, "{}", clock.value());
    let later = sky_clock(&calendar, Seconds::new(15.25 * 86_400.0));
    assert!((later.value() - clock.value()).rem_euclid(86_400.0) < 1e-6);
}

/// Stepping at 60 Hz fills the grid a row per step at each second's own time, so once a second's steps are done the
/// grid is bit for bit the one a skip to that second fills at once (`weather.md` §6; WTH-06 through the facade).
#[test]
fn stepped_phases_match_a_skip() {
    for seed in [3, 77] {
        let mut stepped = world(seed);
        for k in 1..240_u32 {
            stepped.step(Seconds::new(f64::from(k) / 60.0), 60);
        }
        let mut skipped = world(seed);
        skipped.skip(Seconds::new(3.0), 4);
        assert_eq!(stepped.grid().digest(), skipped.grid().digest(), "seed {seed}");
        assert_eq!(stepped.driver().digest(), skipped.driver().digest(), "seed {seed}");
    }
}

/// A world saved after a day and restored carries on to the same weather as the one that never stopped.
#[test]
fn save_and_restore_round_trip() {
    let mut first = world(5);
    first.skip(Seconds::new(86_400.0 + 1234.0), 2);
    let saved = first.save();
    let mut second = WeatherWorld::restore(saved, SIZE, Meters::new(8000.0), ground());
    assert_eq!(second.grid().digest(), first.grid().digest());
    first.skip(Seconds::new(2.0 * 86_400.0), 2);
    second.skip(Seconds::new(2.0 * 86_400.0), 3);
    assert_eq!(second.grid().digest(), first.grid().digest());
    assert_eq!(second.driver().digest(), first.driver().digest());
    assert_eq!(second.covers(), first.covers());
}

/// A world saved part way through a second, its grid half filled, goes on bit for bit after its restore: grid, cover
/// and driver, step by step (decisions §486; the first save refilled the grid at its tick, and the cover parted).
#[test]
fn a_save_part_way_through_a_second_goes_on_bit_for_bit() {
    let mut first = world(7);
    first.skip(Seconds::new(3600.0), 2);
    let start = first.tick().value();
    let at = |k: u32| Seconds::new(start + f64::from(k) / 240.0);
    for k in 1..=241 + 3 {
        first.step(at(k), 240);
    }
    let mut second = WeatherWorld::restore(first.save(), SIZE, Meters::new(8000.0), ground());
    assert_eq!(second.grid().digest(), first.grid().digest());
    for k in 245..=245 + 480 {
        first.step(at(k), 240);
        second.step(at(k), 240);
        assert_eq!(second.grid().digest(), first.grid().digest(), "step {k}");
        assert_eq!(second.covers(), first.covers(), "step {k}");
    }
    assert_eq!(second.driver().digest(), first.driver().digest());
}

/// A skip steps the ground in stretches that end on the driver's 600 s sub-steps, so a day skipped in two parts split
/// on a sub-step equals one skip; a skip strikes nothing, and the snapshot carries the cover under the viewer.
#[test]
fn skips_step_the_ground_alike() {
    let mut once = world(9);
    once.skip(Seconds::new(86_400.0), 2);
    let mut twice = world(9);
    twice.skip(Seconds::new(39_600.0), 2);
    twice.skip(Seconds::new(86_400.0), 4);
    assert_eq!(once.covers(), twice.covers());
    assert!(once.take_strikes().is_empty());
    let snapshot = once.snapshot(Seconds::new(86_400.0), Meters::new(1.0), Meters::new(1.0), Meters::new(0.0));
    assert_eq!(snapshot.unwrap().cover, once.covers()[0]);
}
