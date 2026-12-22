//! The level of detail's scenes (`lod.md` §5, plan 1.41): the whole step against its budget, reducing and waking
//! apart, and what the town went through.

use kn_stress::lod::bench::{determinism, measure};
use kn_stress::lod::{LodKind, round_trip};

use super::budget::Shape;
use super::{Family, Opts};
use crate::report::{Check, Line, Report, Trip};

/// The level-of-detail family.
pub const FAMILY: Family = Family {
    name: "lod",
    about: "the level of detail's scenes, L4 so far: a town's grid reduced far away and woken by lightning",
    scenes: || LodKind::ALL.iter().map(|k| k.name()).collect(),
    find: |s| LodKind::by_name(s).map(LodKind::name),
    defaults: |_| (600, 1800),
    measure: run,
    hashes,
    save,
};

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = LodKind::by_name(name)?;
    let m = measure(kind, o.scale, o.warm, o.frames)?;
    let b = kind.budget();
    let shape = Shape { average: b.total.0, worst: b.total.1, scaled: b.scaled, ratio: b.ratio };
    let r = m.reading;
    let mut lines = shape.lines("whole", o.scale, m.average, m.worst);
    lines.push(Line::faults("failed solves", u64::from(m.faults.0)));
    lines.push(Line::faults("unsettled solves", u64::from(m.faults.1)));
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines,
        notes: vec![
            ("reducing and waking".to_owned(), format!("{:.3} ms average, budget {:.2}", m.lod, b.lod)),
            ("worst frame a strike woke a street".to_owned(), format!("{:.3} ms", m.waking)),
            ("bus nodes".to_owned(), format!("{}, {} reduced", m.size.0, m.size.1)),
            ("streets reduced now".to_owned(), r.reduced.to_string()),
            ("strikes".to_owned(), format!("{}, {} woke a street", r.strikes, r.woken)),
            ("breaker trips".to_owned(), r.trips.to_string()),
            ("cars charging".to_owned(), r.charging.to_string()),
            ("gensets on the grid".to_owned(), format!("{}, {:.0} kW", r.joined, r.output / 1e3)),
        ],
        hash: Some(format!("{:016x}", m.hash)),
        average: Some(m.average),
        ratio: Some(b.ratio),
        ..Report::default()
    })
}

fn hashes(name: &str, scale: u32, frames: u32) -> Vec<Check> {
    LodKind::by_name(name).map_or_else(Vec::new, |kind| {
        let [one, ten] = determinism(kind, scale, frames);
        vec![Check::new(kind.name(), &[(1, one), (10, ten)])]
    })
}

fn save(name: &str, scale: u32, [before, after]: [u32; 2]) -> super::Saved {
    let kind = LodKind::by_name(name)?;
    round_trip(kind, scale, before, after).map(|r| r.map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)))
}
