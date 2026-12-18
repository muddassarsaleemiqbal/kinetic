//! The panel's lines on each bench.

use kn_stress::machines::scenes::Split;

use super::{LINES, lines};
use crate::palette::Tone;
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
    for n in 1..=6 {
        let lab = run(n, 2);
        let l = lines(&lab);
        assert!(l.len() <= LINES, "bench {n}: {} lines", l.len());
        assert!(l.last().is_some_and(|(t, _)| t.contains("F3 panel")), "bench {n}");
    }
}

#[test]
fn the_cold_start_shows_its_day_and_its_battery() {
    let lab = run(1, 2);
    let text: Vec<String> = lines(&lab).into_iter().map(|(t, _)| t).collect();
    assert!(text.first().is_some_and(|t| t.contains("-18 °C") && t.contains("2 batteries at 100 %")), "{text:?}");
    assert!(text.iter().any(|t| t.starts_with("glowing")), "{text:?}");
    assert!(text.iter().any(|t| t.starts_with("battery")), "{text:?}");
}

#[test]
fn a_scene_within_its_budget_is_green_and_past_it_red() {
    let mut lab = run(6, 0);
    lab.frames = vec![Split { machines: 0.1, total: 1.0 }; 10];
    let green = lines(&lab);
    assert!(green.iter().any(|(t, tone)| t.starts_with("machines average") && *tone == Tone::Good), "{green:?}");
    lab.frames = vec![Split { machines: 9.0, total: 30.0 }; 10];
    let red = lines(&lab);
    assert!(red.iter().any(|(t, tone)| t.starts_with("machines average") && *tone == Tone::Bad), "{red:?}");
    assert!(red.iter().any(|(t, tone)| t.starts_with("whole") && *tone == Tone::Bad), "{red:?}");
}

#[test]
fn benches_three_and_five_show_each_station() {
    let mut lab = run(3, 2);
    for _ in 0..5 {
        let text: Vec<String> = lines(&lab).into_iter().map(|(t, _)| t).collect();
        assert!(text.first().is_some_and(|t| t.starts_with("bench 3")), "{text:?}");
        assert!(text.len() <= LINES, "{text:?}");
        lab.act(Act::NextStation);
        lab.build();
        lab.frame();
    }
    let mut lab = run(5, 2);
    for want in ["cell lab", "crank rig", "tank wagons"] {
        let text: Vec<String> = lines(&lab).into_iter().map(|(t, _)| t).collect();
        assert!(text.first().is_some_and(|t| t.contains(want)), "{want}: {text:?}");
        assert!(text.iter().any(|t| t.contains("Tab station")), "{text:?}");
        lab.act(Act::NextStation);
        lab.build();
        lab.frame();
    }
}
