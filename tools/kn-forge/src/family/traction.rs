//! Traction's scenes (`tyres-tracks-rail.md` §6, plan 1.14): C1 (a hundred pickups on mixed ground), C2 (dozers and
//! excavators), C3 (a train over a yard and a grade) and C4 (tractors ploughing), the traction's share of a frame and
//! the whole against §6.2's budgets, which are set at ×1. C1's hash is one lane's ten pickups.

use kn_stress::traction::{c2, mixed, plough, train};

use super::{Family, Opts};
use crate::report::{Check, Line, Report, Trip};

/// The traction family.
pub const FAMILY: Family = Family {
    name: "traction",
    about: "traction's scenes C1-C4: pickups on mixed ground, dozers and excavators, a train, tractors ploughing",
    scenes: || SCENES.to_vec(),
    find,
    defaults: |name| if name == PLOUGH { (60, 700) } else { (60, 10) },
    measure: run,
    soak: None,
    hashes,
    save,
};

const MIXED: &str = "C1-mixed";
const DIG: &str = "C2-dig";
const TRAIN: &str = "C3-train";
const PLOUGH: &str = "C4-plough";
const SCENES: [&str; 4] = [MIXED, DIG, TRAIN, PLOUGH];

/// C3's wagons at ×1 (its bench's default).
const WAGONS: u32 = 40;

fn find(name: &str) -> Option<&'static str> {
    let lower = name.to_ascii_lowercase();
    SCENES.into_iter().find(|s| {
        let n = s.to_ascii_lowercase();
        n == lower || n.split('-').any(|part| part == lower)
    })
}

/// The traction's and the whole frame's averages and worsts, ms, and their budget.
type Times = ((f64, f64), (f64, f64), ((f64, f64), (f64, f64)));

fn times(name: &str, o: &Opts) -> Option<Times> {
    let k = o.scale.max(1);
    match name {
        MIXED => mixed::measure(k, o.warm, o.frames)
            .map(|m| (m.traction, m.total, (mixed::BUDGET.traction, mixed::BUDGET.total))),
        DIG => c2::measure(k, o.warm, o.frames).map(|m| (m.traction, m.total, (c2::BUDGET.traction, c2::BUDGET.total))),
        TRAIN => train::measure::measure(WAGONS.saturating_mul(k), o.warm, o.frames)
            .map(|m| (m.traction, m.total, (train::measure::BUDGET.traction, train::measure::BUDGET.total))),
        PLOUGH => plough::measure(k, o.warm, o.frames)
            .map(|m| (m.traction, m.total, (plough::BUDGET.traction, plough::BUDGET.total))),
        _ => None,
    }
}

fn run(name: &str, o: &Opts) -> Option<Report> {
    let name = find(name)?;
    let (traction, total, (bt, bw)) = times(name, o)?;
    let at1 = |x: f64| (o.scale == 1).then_some(x);
    let mut notes = Vec::new();
    if name == TRAIN {
        notes.push(("wagons".to_owned(), WAGONS.saturating_mul(o.scale.max(1)).to_string()));
    }
    Some(Report {
        family: FAMILY.name,
        scene: name.to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines: vec![
            Line::time("traction average", traction.0, at1(bt.0)),
            Line::time("traction worst", traction.1, at1(bt.1)),
            Line::time("whole average", total.0, at1(bw.0)),
            Line::time("whole worst", total.1, at1(bw.1)),
        ],
        notes,
        ..Report::default()
    })
}

fn hashes(name: &str, scale: u32, frames: u32) -> Vec<Check> {
    let k = scale.max(1);
    // Read before a scene runs: a world's step can leave this thread in a pool of one (`crate::contain`).
    let threads = rayon::current_num_threads();
    let pair = |what: &str, (wide, one): (Option<u64>, Option<u64>)| Check::new(what, &[(1, one), (threads, wide)]);
    match find(name) {
        Some(MIXED) => vec![pair(MIXED, mixed::determinism(&[0], 10, frames))],
        Some(DIG) => {
            let [dozers, diggers] = c2::determinism(k, frames);
            vec![pair("dozers", dozers), pair("excavators", diggers)]
        }
        Some(TRAIN) => vec![pair(TRAIN, train::measure::determinism(WAGONS.saturating_mul(k), frames))],
        Some(PLOUGH) => vec![pair(PLOUGH, plough::determinism(k, frames))],
        _ => Vec::new(),
    }
}

fn save(name: &str, scale: u32, [before, after]: [u32; 2]) -> super::Saved {
    let k = scale.max(1);
    let trip = match find(name)? {
        MIXED => mixed::round_trip(k, before, after),
        DIG => c2::round_trip(k, before, after),
        TRAIN => train::measure::round_trip(WAGONS.saturating_mul(k), before, after),
        PLOUGH => plough::round_trip(k, before, after),
        _ => None,
    };
    trip.map(|r| r.map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)))
}
