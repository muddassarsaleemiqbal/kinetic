//! G1, the shared normal frame (`consistency.md` §3.1, plan 1.41): every system in one world, each system's time held to
//! its own row of the frame's budget and the whole frame to 8 ms average and 12 ms worst.

use kn_stress::shared::{Row, WHOLE, determinism, measure, round_trip};

use super::{Family, Opts};
use crate::report::{Check, Line, Report, Trip};

/// The shared frame.
pub const FAMILY: Family = Family {
    name: "shared",
    about: "the shared normal frame G1: every system in one world, each held to its share",
    scenes: || vec![G1],
    find: |s| (s.eq_ignore_ascii_case(G1) || s.eq_ignore_ascii_case("g1")).then_some(G1),
    defaults: |_| (600, 60),
    measure: run,
    soak: None,
    hashes,
    save,
};

const G1: &str = "G1-frame";

/// G1 has one size, the normal frame's, so its scale is always 1.
fn run(name: &str, o: &Opts) -> Option<Report> {
    if name != G1 {
        return None;
    }
    let (m, site) = measure(o.warm, o.frames)?;
    let mut lines = vec![
        Line::time("whole average", m.whole.0, Some(WHOLE.0)),
        Line::time("whole worst", m.whole.1, Some(WHOLE.1)),
    ];
    for row in Row::ALL.into_iter().filter(|r| r.built()) {
        let (average, worst) = row.share();
        lines.push(Line::time(&format!("{} average", row.name()), m.average.get(row), Some(average)));
        lines.push(Line::time(&format!("{} worst", row.name()), m.worst.get(row), Some(worst)));
    }
    lines.push(Line::faults("unbalanced soil", u64::from(!m.balanced)));
    lines.push(Line::faults("failed solves", u64::from(m.faults.0)));
    let waiting: Vec<&str> = Row::ALL.into_iter().filter(|r| !r.built()).map(Row::name).collect();
    let kept: f64 = Row::ALL.into_iter().filter(|r| !r.built()).map(|r| r.share().0).sum();
    let held = site.held();
    Some(Report {
        family: FAMILY.name,
        scene: name.to_owned(),
        scale: 1,
        frames: o.frames,
        warm: o.warm,
        lines,
        notes: vec![
            ("not built yet".to_owned(), format!("{}: {kept:.2} ms of the frame is theirs", waiting.join(", "))),
            ("people".to_owned(), format!("{:?}", site.people())),
            ("damage".to_owned(), format!("{:?}", site.damage())),
            ("lightning".to_owned(), format!("{:?}", site.struck())),
            ("tiers the manager would hold".to_owned(), format!("{:?}, traffic {:?}", held.vehicles, held.traffic)),
        ],
        hash: Some(format!("{:016x}", m.hash)),
        average: Some(m.whole.0),
        ..Report::default()
    })
}

fn hashes(name: &str, _: u32, frames: u32) -> Vec<Check> {
    if name != G1 {
        return Vec::new();
    }
    let [one, ten] = determinism(frames);
    vec![Check::new(G1, &[(1, one), (10, ten)])]
}

fn save(name: &str, _: u32, [before, after]: [u32; 2]) -> super::Saved {
    if name != G1 {
        return None;
    }
    Some(round_trip(before, after)?.map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)))
}
