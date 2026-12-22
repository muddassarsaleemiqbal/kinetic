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
