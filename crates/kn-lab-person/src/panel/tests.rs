//! The panel's lines on each bench.

use kn_stress::person::SiteSplit;

use super::{LINES, Tone, lines};
use crate::sim::{Act, Lab};

/// The lab on bench `n`, built and run `frames` frames.
fn run(n: u8, frames: usize) -> Lab {
    let mut lab = Lab::new();
    lab.act(Act::Bench(n));
    lab.build();
    for _ in 0..frames {
        lab.frame();
    }
    lab
}

#[test]
fn every_bench_fits_the_panel_and_names_its_keys() {
    for n in kn_stress::person::PersonBench::ALL.map(kn_stress::person::PersonBench::number) {
        let lab = run(n, 2);
        assert_eq!(lab.bench, n, "its key does not open it");
        let l = lines(&lab);
        assert!(l.len() <= LINES, "bench {n}: {} lines", l.len());
        assert!(l.last().is_some_and(|(t, _)| t.starts_with("keys:")), "bench {n}");
    }
}

#[test]
fn a_scene_within_its_budget_is_green_and_past_it_red() {
    let mut lab = run(6, 0);
    lab.frames = vec![SiteSplit { control: 0.01, physics: 0.1, crowd: 0.0 }; 10];
    let green = lines(&lab);
    assert!(green.iter().any(|(t, tone)| t.starts_with("person average") && *tone == Tone::Good), "{green:?}");
    lab.frames = vec![SiteSplit { control: 1.0, physics: 80.0, crowd: 0.0 }; 10];
    let red = lines(&lab);
    assert!(red.iter().any(|(t, tone)| t.starts_with("person average") && *tone == Tone::Bad), "{red:?}");
}

#[test]
fn the_comfort_overlay_shows_physiology() {
    let mut lab = run(5, 2);
    lab.act(Act::Overlay);
    lab.act(Act::Overlay);
    let l = lines(&lab);
    assert!(l.iter().any(|(t, _)| t.starts_with("person 0: core")), "{l:?}");
}
