//! The panel's lines on each bench.

use super::{LINES, lines};
use crate::palette::Tone;
use crate::sim::{Act, Kind, Lab};

#[test]
fn every_bench_and_ground_fits_the_panel_and_names_its_keys() {
    let mut lab = Lab::new();
    for _ in 0..4 {
        lab.frame();
        let l = lines(&lab);
        assert!(l.len() <= LINES, "{} lines", l.len());
        assert!(l.last().is_some_and(|(t, _)| t.contains("F3 panel")));
        lab.act(Act::Ground);
    }
    lab.act(Act::Bench(2));
    for _ in 0..5 {
        lab.build();
        lab.frame();
        let l = lines(&lab);
        assert!(l.len() <= LINES && l.first().is_some_and(|(t, _)| t.starts_with("bench 2")), "{l:?}");
        lab.act(Act::Sweep);
    }
    lab.act(Act::Bench(4));
    for _ in 0..3 {
        lab.build();
        lab.frame();
        let l = lines(&lab);
        assert!(l.len() <= LINES && l.first().is_some_and(|(t, _)| t.starts_with("bench 4")), "{l:?}");
        lab.act(Act::Next);
    }
    lab.act(Act::Bench(5));
    for _ in 0..4 {
        lab.build();
        lab.frame();
        let l = lines(&lab);
        assert!(l.len() <= LINES && l.first().is_some_and(|(t, _)| t.starts_with("bench 5")), "{l:?}");
        lab.act(Act::Next);
    }
    lab.act(Act::Bench(6));
    for kind in [Kind::Crawlers, Kind::Train, Kind::Plough] {
        lab.scene = (kind, 0);
        lab.checked = Some((kind, 1, vec![(Some(1), Some(2))]));
        lab.build();
        lab.frame();
        let l = lines(&lab);
        assert!(l.len() <= LINES, "{kind:?}: {} lines", l.len());
        assert!(l.iter().any(|(t, tone)| t.contains("different hashes") && *tone == Tone::Bad), "{l:?}");
    }
}

/// Every key the traction lab offers, apart from the ones that only move about it.
const EVERY: &[Act] =
    &[Act::Less, Act::More, Act::Sweep, Act::Deflate, Act::Inflate, Act::Puncture, Act::Wear, Act::Check];

/// Played clean (plan 1.14's gate): every station of every bench takes every key, in order, and after each one the
/// panel still reads as a panel. A few frames after each key is enough: a line that is wrong is wrong at once, and
/// this lab's frames are the dearest in the build. No line may run past the panel's count, nothing may come out as a number that is
/// not a number, and the key list stays last.
#[test]
fn every_station_takes_every_key_and_still_reads() {
    for bench in 1..=6 {
        let mut lab = Lab::new();
        lab.act(Act::Bench(bench));
        lab.build();
        for station in 0..8 {
            if station > 0 {
                if !lab.act(Act::Next) {
                    break;
                }
                lab.build();
            }
            for act in EVERY {
                lab.act(*act);
                for _ in 0..4 {
                    lab.frame();
                }
                let l = lines(&lab);
                assert!(l.len() <= LINES, "bench {bench} station {station} on {act:?}: {} lines", l.len());
                for (text, _) in &l {
                    // By word, so that a line about inflating is not taken for an infinity.
                    let bad = text.split_whitespace().any(|w| matches!(w.trim_matches(','), "NaN" | "inf" | "-inf"));
                    assert!(!bad, "bench {bench} station {station} on {act:?}: {text}");
                }
                assert!(l.last().is_some_and(|(t, _)| t.contains("F3 panel")), "bench {bench} station {station}");
            }
        }
    }
}
