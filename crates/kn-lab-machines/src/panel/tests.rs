//! The panel's lines on each bench.

use kn_stress::machines::scenes::Split;

use kn_stress::machines::scenes::MachineKind;

use super::{LINES, lines, ram_line};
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
fn benches_three_four_and_five_show_each_station() {
    let mut lab = run(3, 2);
    for _ in 0..5 {
        let text: Vec<String> = lines(&lab).into_iter().map(|(t, _)| t).collect();
        assert!(text.first().is_some_and(|t| t.starts_with("bench 3")), "{text:?}");
        assert!(text.len() <= LINES, "{text:?}");
        lab.act(Act::NextStation);
        lab.build();
        lab.frame();
    }
    let mut lab = run(4, 2);
    for want in ["powershift", "split μ", "PTO"] {
        let text: Vec<String> = lines(&lab).into_iter().map(|(t, _)| t).collect();
        assert!(text.first().is_some_and(|t| t.starts_with("bench 4") && t.contains(want)), "{want}: {text:?}");
        assert!(text.iter().any(|t| t.contains("Tab station")), "{text:?}");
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

#[test]
fn a_scene_shows_the_ram_beside_its_budget_at_one_and_eight_times() {
    let lab = run(6, 1);
    assert!(lines(&lab).iter().any(|(t, _)| t.starts_with("RAM ")), "{:?}", lines(&lab));
    assert_eq!(
        ram_line(MachineKind::Yard, 1, 412.4),
        "RAM 412 MB resident, the renderer included, the scene's budget alone 80 MB"
    );
    assert_eq!(
        ram_line(MachineKind::Engines, 8, 1000.0),
        "RAM 1000 MB resident, the renderer included, the scene's budget alone 900 MB"
    );
    assert_eq!(ram_line(MachineKind::Gensets, 2, 90.0), "RAM 90 MB resident, the renderer included");
}

/// As many stations as the longest bench has; a shorter one goes round again.
const STATIONS: usize = 17;

/// Every act the keys offer, apart from the ones that only move about the lab.
const EVERY: &[Act] = &[
    Act::Colder,
    Act::Warmer,
    Act::Batteries,
    Act::Fill,
    Act::Charge,
    Act::Glow,
    Act::Strap,
    Act::LoadDown,
    Act::LoadUp,
    Act::Synchronise,
    Act::Force,
    Act::Fuel,
    Act::Excite,
    Act::Open,
    Act::Sharing,
    Act::ShiftUp,
    Act::ShiftDown,
    Act::Throttle,
    Act::Start,
    Act::Jam,
    Act::LosePhase,
    Act::Unplug,
    Act::Gates,
    Act::Tow,
    Act::Soak,
    Act::Weaken,
    Act::Nail,
    Act::Barrier,
    Act::Pump,
    Act::Reset,
    Act::Warp,
];

/// Played clean (plan 1.19's gate): every station of every bench takes every key the lab offers, in order, and
/// after each one its panel still reads as a panel. Nothing may come out as a number that is not a number, no line
/// may run past the panel's width or its count, and the bench's last line stays its key list.
#[test]
fn every_station_takes_every_key_and_still_reads() {
    for bench in 1..=6 {
        let mut lab = run(bench, 2);
        for station in 0..STATIONS {
            if station > 0 && !lab.act(Act::NextStation) {
                break;
            }
            lab.build();
            for act in EVERY {
                lab.act(*act);
                for _ in 0..20 {
                    lab.frame();
                }
                let l = lines(&lab);
                assert!(l.len() <= LINES, "bench {bench} station {station} on {act:?}: {} lines", l.len());
                for (text, _) in &l {
                    // By word, so that a line about inflating or information is not taken for an infinity.
                    let bad = text.split_whitespace().any(|w| matches!(w.trim_matches(','), "NaN" | "inf" | "-inf"));
                    assert!(!bad, "bench {bench} station {station} on {act:?}: {text}");
                }
                assert!(!lab.note.contains("NaN"), "bench {bench} station {station} on {act:?}: {}", lab.note);
                // Its own keys, and not those of bench 6's scenes.
                let own = if bench == 6 { "Tab scene" } else { "Tab station" };
                assert!(l.last().is_some_and(|(t, _)| t.contains(own)), "bench {bench} station {station}: {l:?}");
            }
        }
    }
}

/// Played clean, at random: the same keys, but in an order nobody chose, so that faults pile on each other the
/// way a player's do. A seeded counter picks them, so a failure can be run again; each station takes 150 presses
/// with a few frames between, and the panel must read after every one of them.
#[test]
fn stations_take_their_keys_in_any_order() {
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    let mut next = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    for bench in 1..=6 {
        let mut lab = run(bench, 2);
        for station in 0..STATIONS {
            if station > 0 && !lab.act(Act::NextStation) {
                break;
            }
            lab.build();
            for press in 0..150 {
                let pick = usize::try_from(next() % 64).unwrap_or(0);
                let Some(act) = EVERY.get(pick % EVERY.len()) else { break };
                lab.act(*act);
                for _ in 0..3 {
                    lab.frame();
                }
                let l = lines(&lab);
                assert!(l.len() <= LINES, "bench {bench} station {station} press {press}: {} lines", l.len());
                for (text, _) in &l {
                    let bad = text.split_whitespace().any(|w| matches!(w.trim_matches(','), "NaN" | "inf" | "-inf"));
                    assert!(!bad, "bench {bench} station {station} press {press} on {act:?}: {text}");
                }
                // And nothing drawn may stand nowhere: a number that is not a number in a machine reaches the
                // picture as a piece with no place, which is worse to look at than a wrong reading.
                let drawn = crate::works::works(&lab, 1e-3);
                let lost = drawn.iter().any(|b| !b.at.position.is_finite() || !b.at.rotation.is_finite());
                assert!(!lost, "bench {bench} station {station} press {press} on {act:?}: a piece stands nowhere");
            }
        }
    }
}
