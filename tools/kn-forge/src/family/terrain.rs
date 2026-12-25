//! Terrain's scenes T1 to T6 (`terrain.md` §7.2, plan 1.10): the terrain's own share of a frame against its budget,
//! the ledger checked every frame.

use kn_stress::terrain::TerrainKind;
use kn_stress::terrain::bench::{determinism, measure};

use super::budget::Shape;
use super::{Family, Opts};
use crate::report::{Check, Line, Report, Trip};

/// A scene's four-hour run, for the gate's row S3.
fn hours(name: &str, scale: u32, want: &kn_stress::soak::Soak) -> Option<kn_stress::soak::Soaked> {
    Some(kn_stress::terrain::bench::soak(TerrainKind::by_name(name)?, scale, want))
}

/// The terrain family.
pub const FAMILY: Family = Family {
    name: "terrain",
    about: "terrain's scenes T1-T6: digging, mud, dozers, tillage, streaming, everything",
    scenes: || TerrainKind::ALL.iter().map(|k| k.name()).collect(),
    find: |s| TerrainKind::by_name(s).map(TerrainKind::name),
    defaults: |_| (600, 60),
    measure: run,
    soak: Some(hours),
    hashes,
    save,
};

fn budget(kind: TerrainKind) -> Shape {
    let b = kind.budget();
    Shape { average: b.average, worst: b.worst, scaled: b.scaled, ratio: b.ratio }
}

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = TerrainKind::by_name(name)?;
    let m = measure(kind, o.scale, o.warm, o.frames);
    let b = budget(kind);
    let mut lines = b.lines("terrain", o.scale, m.average, m.worst);
    lines.push(Line::faults("unbalanced ledger frames", u64::from(m.unbalanced)));
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines,
        notes: vec![
            ("physics average".to_owned(), format!("{:.3} ms", m.physics)),
            ("dug".to_owned(), format!("{} ticks", m.dug)),
        ],
        hash: Some(format!("{:016x}", m.hash)),
        average: Some(m.average),
        ratio: Some(b.ratio),
        ..Report::default()
    })
}

fn hashes(name: &str, scale: u32, frames: u32) -> Vec<Check> {
    TerrainKind::by_name(name).map_or_else(Vec::new, |kind| {
        let [one, ten] = determinism(kind, scale, frames);
        vec![Check::new(kind.name(), &[(1, one), (10, ten)])]
    })
}

fn save(name: &str, scale: u32, [before, after]: [u32; 2]) -> super::Saved {
    let kind = TerrainKind::by_name(name)?;
    Some(
        kn_stress::terrain::keep::round_trip(kind, scale, before, after)
            .map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)),
    )
}
