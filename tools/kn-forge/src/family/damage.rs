//! Damage and wear's scenes DW1 to DW6 (`damage-wear.md` §5, plan 1.29): damage and wear's share of a frame against
//! its budget, and what happened in the scene.

use kn_stress::damage::DamageKind;
use kn_stress::damage::bench::{determinism, measure};

use super::budget::Shape;
use super::{Family, Opts};
use crate::report::{Check, Report, Trip};

/// A scene's four-hour run, for the gate's row S3.
fn hours(name: &str, scale: u32, want: &kn_stress::soak::Soak) -> Option<kn_stress::soak::Soaked> {
    kn_stress::damage::bench::soak(DamageKind::by_name(name)?, scale, want)
}

/// The damage-and-wear family.
pub const FAMILY: Family = Family {
    name: "damage",
    about: "damage and wear's scenes DW1-DW6: a collapse, a pile-up, a crane year, fleet wear, fires, everything",
    scenes: || DamageKind::ALL.iter().map(|k| k.name()).collect(),
    find: |s| DamageKind::by_name(s).map(DamageKind::name),
    defaults: |_| (600, 60),
    measure: run,
    soak: Some(hours),
    hashes,
    save,
};

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = DamageKind::by_name(name)?;
    let m = measure(kind, o.scale, o.warm, o.frames)?;
    let b = kind.budget();
    let b = Shape { average: b.average, worst: b.worst, scaled: b.scaled, ratio: b.ratio };
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines: b.lines("damage", o.scale, m.average, m.worst),
        notes: vec![
            ("physics average".to_owned(), format!("{:.3} ms", m.physics)),
            ("networks average".to_owned(), format!("{:.3} ms", m.networks)),
            ("whole worst".to_owned(), format!("{:.3} ms", m.total_worst)),
            ("happened".to_owned(), format!("{:?}", m.count)),
        ],
        hash: Some(format!("{:016x}", m.hash)),
        average: Some(m.average),
        ratio: Some(b.ratio),
        ..Report::default()
    })
}

fn hashes(name: &str, scale: u32, frames: u32) -> Vec<Check> {
    DamageKind::by_name(name).map_or_else(Vec::new, |kind| {
        let [one, ten] = determinism(kind, scale, frames);
        vec![Check::new(kind.name(), &[(1, one), (10, ten)])]
    })
}

fn save(name: &str, scale: u32, [before, after]: [u32; 2]) -> super::Saved {
    let kind = DamageKind::by_name(name)?;
    let r = kn_stress::damage::round_trip(kind, scale, before, after)?;
    Some(r.map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)))
}
