//! A hot-spot's Miner sum and time skips against hand counts.

mod crane;

use kn_units::{Pascals, Seconds};

use super::{HotSpot, Segment};
use crate::crack::Stage;
use crate::sn::{Curve, Detail};

fn mpa(value: f64) -> Pascals {
    Pascals::new(value * 1e6)
}

/// One load cycle from zero to `peak` and back, as samples.
fn swing(hot: &mut HotSpot, peak: f64) {
    hot.sample(mpa(peak));
    hot.sample(mpa(0.0));
}

/// STR-06 streamed: a category 80 weld takes 5 × 10⁵ cycles of 120 MPa, then 50 MPa cycles until it breaks. Hand:
/// 1,778,921 cycles into the second block (`sn::tests`). The stream holds its first cycle open as residue, so it
/// breaks a cycle late at most: within 0.1 %.
#[test]
fn str_06_a_streamed_weld_breaks_on_the_hand_cycle() {
    let mut hot = HotSpot::new(Detail::welded(mpa(80.0)));
    hot.sample(mpa(0.0));
    for _ in 0..500_000 {
        swing(&mut hot, 120.0);
    }
    let mut second = 0_u32;
    while hot.damage() < 1.0 && second < 3_000_000 {
        swing(&mut hot, 50.0);
        second += 1;
    }
    let error = (f64::from(second) / 1_778_920.729 - 1.0).abs();
    assert!(error < 1e-3, "broke {second} cycles into the second block");
    assert_eq!(hot.stage(), Stage::Fractured);
}

/// STR-07's damage check: 1,000 cycles of 120 MPa on category 80, with the residue, are D = 1000 / 592,593 within
/// 1e-6, in `f64`.
#[test]
fn str_07_a_thousand_cycles_sum_exactly() {
    let mut hot = HotSpot::new(Detail::welded(mpa(80.0)));
    hot.sample(mpa(0.0));
    for _ in 0..1000 {
        swing(&mut hot, 120.0);
    }
    let expected = 1000.0 / 592_592.592_6;
    assert!((hot.damage_with_residue() / expected - 1.0).abs() < 1e-6);
    assert!((hot.damage() / (999.0 / 592_592.592_6) - 1.0).abs() < 1e-6, "the first cycle stays open");
}

/// A skip at the duty rate equals the cycles it stands for, in any order of segments: after ten live cycles of
/// 120 MPa (one a minute), 100 minutes working and 100 at half duty add 150 cycles' damage, as 150 live cycles do,
/// and the time past the segments is idle.
#[test]
fn a_time_skip_adds_what_the_live_cycles_would() {
    let mut live = HotSpot::new(Detail::welded(mpa(80.0)));
    live.sample(mpa(0.0));
    for _ in 0..10 {
        swing(&mut live, 120.0);
        live.end_duty_cycle(Seconds::new(60.0));
    }
    let mut skipped = live.clone();
    let mut reversed = live.clone();
    for _ in 0..150 {
        swing(&mut live, 120.0);
    }
    let working = Segment { duration: Seconds::new(6000.0), share: 1.0 };
    let half = Segment { duration: Seconds::new(6000.0), share: 0.5 };
    let skip = skipped.advance_calendar(Seconds::new(20_000.0), &[working, half]);
    reversed.advance_calendar(Seconds::new(12_000.0), &[half, working]);
    assert_eq!(skip.cracked_after, None);
    assert!((skipped.damage() / live.damage() - 1.0).abs() < 1e-12);
    assert!((reversed.damage() / skipped.damage() - 1.0).abs() < 1e-12);
    let unit = 1.0 / Curve::steel(mpa(80.0)).cycles(mpa(120.0)).unwrap_or(f64::INFINITY);
    assert!((skipped.damage() / (159.0 * unit) - 1.0).abs() < 1e-12);
}

/// The crack: invisible below D = 0.75; at 0.875 its ratio is ¼, leaving 87.5 % of the stiffness and 83.75 % of
/// the strength; broken at 1.
#[test]
fn the_crack_shows_from_three_quarters_and_softens_the_section() {
    assert_eq!(Stage::at(0.5), Stage::Initiating { remaining: 0.5 });
    let half_grown = Stage::at(0.875);
    assert!((half_grown.ratio() - 0.25).abs() < 1e-12);
    assert!((half_grown.stiffness() - 0.875).abs() < 1e-12);
    assert!((half_grown.strength() - 0.8375).abs() < 1e-12);
    assert_eq!(Stage::at(1.0).strength(), 0.0);
}

/// A weld broken before a skip is broken as it begins, whatever its duty rate; it said it had broken before that.
#[test]
fn a_broken_weld_is_broken_as_a_skip_begins() {
    let mut hot = HotSpot::new(Detail::welded(mpa(80.0)));
    while hot.damage() < 1.0 {
        swing(&mut hot, 400.0);
    }
    let day = Seconds::new(86_400.0);
    let skip = hot.advance_calendar(day, &[Segment { duration: day, share: 1.0 }]);
    assert_eq!(skip.fractured_after, Some(Seconds::new(0.0)));
    assert_eq!(skip.cracked_after, None);
}
