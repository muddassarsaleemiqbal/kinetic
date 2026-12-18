//! STR-10's fatigue year: a crane's welds through 25,000 lifts, a few live and the rest skipped at the duty rate.

use std::time::Instant;

use kn_units::{Pascals, Seconds};

use crate::crack::Stage;
use crate::hotspot::{HotSpot, Segment};
use crate::sn::Detail;

/// A year of 365.25 days, in seconds.
const YEAR: f64 = 31_557_600.0;

/// The lifts in the year.
const LIFTS: f64 = 25_000.0;

/// The lifts run live before the skip.
const LIVE: u32 = 20;

/// The categories the bench's welds take in turn, in MPa.
const CATEGORIES: [f64; 8] = [36.0, 50.0, 56.0, 71.0, 80.0, 90.0, 100.0, 112.0];

/// One weld: its detail category and the stress range one lift puts through it, both in MPa.
fn weld(index: u32) -> (f64, f64) {
    let category = CATEGORIES.get(usize::try_from(index % 8).unwrap_or(0)).copied().unwrap_or(36.0);
    (category, 160.0 + f64::from(index / 8) * 5.0)
}

/// One lift at 10 Hz: dead load, two minutes of raising, a hold with the load swaying 10 MPa below its peak (under
/// every category's cut-off), and lowering.
fn lift(hot: &mut HotSpot, range: f64) {
    let dead = 20e6;
    for step in 0..1200_u32 {
        let time = f64::from(step) / 10.0;
        let stress = match time {
            t if t < 30.0 => dead + range * 1e6 * t / 30.0,
            t if t < 90.0 => dead + range * 1e6 - 5e6 * (1.0 - kn_math::det::cos(t - 30.0)),
            t => dead + range * 1e6 * (1.0 - (t - 90.0) / 30.0).max(0.0),
        };
        hot.sample(Pascals::new(stress));
    }
}

/// The year for a set of welds: `LIVE` lifts each, then the rest of the year skipped.
fn year(welds: &mut [(HotSpot, f64)]) -> Vec<(Option<Seconds>, Option<Seconds>)> {
    let period = YEAR / LIFTS;
    welds
        .iter_mut()
        .map(|(hot, range)| {
            hot.sample(Pascals::new(20e6));
            for _ in 0..LIVE {
                lift(hot, *range);
                hot.end_duty_cycle(Seconds::new(period));
            }
            let rest = YEAR - f64::from(LIVE) * period;
            let skip =
                hot.advance_calendar(Seconds::new(rest), &[Segment { duration: Seconds::new(rest), share: 1.0 }]);
            (skip.cracked_after, skip.fractured_after)
        })
        .collect()
}

/// The bench on `threads` threads, each taking a run of the 64 welds.
fn bench(threads: usize) -> Vec<(f64, Option<Seconds>, Option<Seconds>)> {
    let mut welds: Vec<(HotSpot, f64)> = (0..64)
        .map(|index| {
            let (category, range) = weld(index);
            (HotSpot::new(Detail::welded(Pascals::new(category * 1e6))), range)
        })
        .collect();
    let size = welds.len().div_ceil(threads);
    let events: Vec<_> = std::thread::scope(|scope| {
        let jobs: Vec<_> = welds.chunks_mut(size).map(|chunk| scope.spawn(move || year(chunk))).collect();
        jobs.into_iter().flat_map(|job| job.join().unwrap_or_default()).collect()
    });
    welds.iter().zip(events).map(|((hot, _), (cracked, fractured))| (hot.damage(), cracked, fractured)).collect()
}

/// STR-10, the fatigue half: 64 welds of eight categories on a crane, 25,000 lifts in a year. Hand, per weld: the
/// lift's range R gives N = 2 × 10⁶ (Δσ_C / R)³ lifts. A weld with N under 25,000 cracks after 0.75 N lifts and
/// breaks after N (the category 36 boss weld at 160 MPa: N = 22,781, cracking at 0.683 of the year and breaking at
/// 0.911); the others end the year at D = 25,000 / N. The stream holds one lift open, so every time and sum is a
/// lift late at most: within 0.5 %. The year runs the same, bit for bit, on 1 and 10 threads, in well under 12 s.
#[test]
fn str_10_a_crane_year_cracks_and_breaks_its_welds_on_the_hand_lifts() {
    let started = Instant::now();
    let one = bench(1);
    let ten = bench(10);
    assert!(started.elapsed().as_secs_f64() < 12.0);
    for (a, b) in one.iter().zip(&ten) {
        assert_eq!(a.0.to_bits(), b.0.to_bits());
        assert_eq!((a.1, a.2), (b.1, b.2));
    }
    let period = YEAR / LIFTS;
    let start = f64::from(LIVE) * period;
    for (index, (damage, cracked, fractured)) in (0..64).zip(one) {
        let (category, range) = weld(index);
        let lifts = 2e6 * (category / range).powi(3);
        let near = |actual: Option<Seconds>, share: f64| {
            actual.is_some_and(|time| ((start + time.value()) / (share * lifts * period) - 1.0).abs() < 5e-3)
        };
        if lifts < LIFTS {
            assert!(near(fractured, 1.0), "weld {index} should break after {lifts} lifts: {fractured:?}");
            assert_eq!(Stage::at(damage), Stage::Fractured);
            assert!(near(cracked, 0.75), "weld {index} should crack after {} lifts: {cracked:?}", 0.75 * lifts);
        } else {
            assert_eq!(fractured, None);
            assert!((damage / (LIFTS / lifts) - 1.0).abs() < 5e-3, "weld {index}: {damage}");
            assert_eq!(cracked.is_some(), LIFTS / lifts >= 0.75, "weld {index}");
        }
    }
    let boss = 2e6 * (36.0_f64 / 160.0).powi(3);
    assert!((boss - 22_781.25).abs() < 1e-6);
}
