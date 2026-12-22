//! The level of detail's scenes (`lod.md` §5, plan 1.41): the whole step against its budget, reducing and waking
//! apart, and what the town went through.

use kn_stress::lod::{LodKind, bench, determinism, monster, round_trip};

use super::budget::Shape;
use super::{Family, Opts};
use crate::report::{Check, Line, Report, Trip};

/// The level-of-detail family.
pub const FAMILY: Family = Family {
    name: "lod",
    about: "the level of detail's scenes, L2 and L4 so far: a 100,000-part vehicle approached and boarded, a town's grid woken by lightning",
    scenes: || LodKind::ALL.iter().map(|k| k.name()).collect(),
    find: |s| LodKind::by_name(s).map(LodKind::name),
    // L2's whole visit, 4 km in, aboard and 4 km out; L4's half minute.
    defaults: |s| if LodKind::by_name(s) == Some(LodKind::Monster) { (13_000, 0) } else { (600, 1800) },
    measure: run,
    hashes,
    save,
};

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = LodKind::by_name(name)?;
    let (whole, worst, found) = match kind {
        LodKind::Monster => vehicle(o)?,
        LodKind::Grid => grid(o)?,
    };
    let b = kind.budget();
    let shape = Shape { average: b.total.0, worst: b.total.1, scaled: b.scaled, ratio: b.ratio };
    let mut lines = shape.lines("whole", o.scale, whole, worst);
    lines.extend(found.lines);
    let mut notes =
        vec![("reducing and waking".to_owned(), format!("{:.3} ms average, budget {:.2}", found.lod, b.lod))];
    notes.extend(found.notes);
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines,
        notes,
        hash: Some(format!("{:016x}", found.hash)),
        average: Some(whole),
        ratio: Some(b.ratio),
        ..Report::default()
    })
}

/// What a scene's run found beside its frames.
struct Found {
    lines: Vec<Line>,
    lod: f64,
    notes: Vec<(String, String)>,
    hash: u64,
}

/// L4's run: its average and worst frames, and the rest.
fn grid(o: &Opts) -> Option<(f64, f64, Found)> {
    let m = bench::measure(o.scale, o.warm, o.frames)?;
    let r = m.reading;
    let found = Found {
        lines: vec![
            Line::faults("failed solves", u64::from(m.faults.0)),
            Line::faults("unsettled solves", u64::from(m.faults.1)),
        ],
        lod: m.lod,
        notes: vec![
            ("worst frame a strike woke a street".to_owned(), format!("{:.3} ms", m.waking)),
            ("bus nodes".to_owned(), format!("{}, {} reduced", m.size.0, m.size.1)),
            ("streets reduced now".to_owned(), r.reduced.to_string()),
            ("strikes".to_owned(), format!("{}, {} woke a street", r.strikes, r.woken)),
            ("breaker trips".to_owned(), r.trips.to_string()),
            ("cars charging".to_owned(), r.charging.to_string()),
            ("gensets on the grid".to_owned(), format!("{}, {:.0} kW", r.joined, r.output / 1e3)),
        ],
        hash: m.hash,
    };
    Some((m.average, m.worst, found))
}

/// L2's run: its average and worst frames, and the rest.
fn vehicle(o: &Opts) -> Option<(f64, f64, Found)> {
    let m = monster::measure(o.scale, o.warm, o.frames)?;
    let r = m.reading;
    let mut notes: Vec<(String, String)> = m
        .tiers
        .iter()
        .enumerate()
        .map(|(k, (n, average, worst))| {
            (format!("LOD{k}"), format!("{n} frames, {average:.3} ms average, {worst:.3} worst"))
        })
        .collect();
    notes.extend([
        ("worst frame a tier changed in".to_owned(), format!("{:.3} ms", m.changing)),
        ("worst frame round an edit".to_owned(), format!("{:.3} ms", m.editing)),
        ("slowest build".to_owned(), format!("{:.0} ms of the 2,000 it has", m.slowest * 1e3)),
        ("tier changes".to_owned(), format!("{} finer, {} coarser", r.changes.0, r.changes.1)),
        ("visits finished".to_owned(), format!("{}, {:.0} m away now, at LOD{}", r.visits, r.gap, r.tier)),
        ("kept while far".to_owned(), format!("{:.2} MB", mega(m.kept))),
        ("welds broken, pieces left behind".to_owned(), format!("{}, {}", m.broken, r.pieces.1)),
        ("worst weld".to_owned(), format!("{:.3} of its ultimate strength", m.weld)),
        ("fuel left, distance run".to_owned(), format!("{:.2} kg, {:.1} m", r.fuel, r.run)),
    ]);
    let lines = vec![
        Line::faults("failed solves", u64::from(m.faults.0)),
        Line::faults("unsettled solves", u64::from(m.faults.1)),
        Line::faults("builds and states lost", u64::from(m.faults.2)),
    ];
    Some((m.average, m.worst, Found { lines, lod: m.lod, notes, hash: m.hash }))
}

/// Bytes as megabytes.
fn mega(bytes: usize) -> f64 {
    f64::from(u32::try_from(bytes).unwrap_or(u32::MAX)) / 1e6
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
