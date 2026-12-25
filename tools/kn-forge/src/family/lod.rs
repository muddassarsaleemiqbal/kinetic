//! The level of detail's scenes (`lod.md` §5, plan 1.41): the whole step against its budget, its own work
//! apart, and what the town went through.

use kn_stress::lod::bench::{LodMeasure, measure};
use kn_stress::lod::{Everything, GridTown, LivingTown, LodKind, determinism, measure_yard, monster, round_trip};

use super::budget::Shape;
use super::{Family, Opts};
use crate::report::{Check, Line, Report, Trip};

/// A scene's four-hour run, for the gate's row S3: only the design's everything scene, the row's L5, since the
/// others each build a different kind of scene.
fn hours(name: &str, scale: u32, want: &kn_stress::soak::Soak) -> Option<kn_stress::soak::Soaked> {
    match LodKind::by_name(name)? {
        LodKind::Everything => Some(kn_stress::lod::bench::soak(Everything::whole(scale)?, want)),
        _ => None,
    }
}

/// The level-of-detail family.
pub const FAMILY: Family = Family {
    name: "lod",
    about: "the level of detail's scenes: L1 a living town, L2 a 100,000-part vehicle boarded, L3 a site of fifty machines, L4 a grid woken by lightning, L5 all of them at once",
    scenes: || LodKind::ALL.iter().map(|k| k.name()).collect(),
    find: |s| LodKind::by_name(s).map(LodKind::name),
    // L2's whole visit, 4 km in, aboard and 4 km out, which is L5's too; half a minute of the others.
    defaults: |s| match LodKind::by_name(s) {
        Some(LodKind::Monster | LodKind::Everything) => (13_000, 0),
        _ => (600, 1800),
    },
    measure: run,
    soak: Some(hours),
    hashes,
    save,
};

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = LodKind::by_name(name)?;
    let (whole, worst, found) = match kind {
        LodKind::Living => town(measure(LivingTown::whole(o.scale)?, o.warm, o.frames)),
        LodKind::Monster => vehicle(o)?,
        LodKind::Site => site(o)?,
        LodKind::Grid => town(measure(GridTown::whole(o.scale)?, o.warm, o.frames)),
        LodKind::Everything => town(measure(Everything::whole(o.scale)?, o.warm, o.frames)),
    };
    let b = kind.budget();
    let shape = Shape { average: b.total.0, worst: b.total.1, scaled: b.scaled, ratio: b.ratio };
    let mut lines = shape.lines("whole", o.scale, whole, worst);
    lines.extend(found.lines);
    let mut notes =
        vec![("level of detail's own work".to_owned(), format!("{:.3} ms average, budget {:.2}", found.lod, b.lod))];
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

/// L1's, L4's or L5's run: its average and worst frames, and the rest.
fn town(m: LodMeasure) -> (f64, f64, Found) {
    let mut notes = vec![("worst frame something woke or came near".to_owned(), format!("{:.3} ms", m.waking))];
    notes.extend(m.notes);
    let lines = m.faults.iter().map(|&(what, n)| Line::faults(what, n)).collect();
    (m.average, m.worst, Found { lines, lod: m.lod, notes, hash: m.hash })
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

/// L3's run: its average and worst frames, and the rest.
fn site(o: &Opts) -> Option<(f64, f64, Found)> {
    let m = measure_yard(o.scale, o.warm, o.frames)?;
    let r = m.reading;
    let lines = vec![
        Line::faults("faults", m.faults.0),
        Line::faults("failed solves", u64::from(m.faults.1)),
        Line::faults("unsettled solves", u64::from(m.faults.2)),
        Line::faults("soil unaccounted for", u64::from(!m.balanced)),
    ];
    let notes = vec![
        ("worst frame a gauge went on in".to_owned(), format!("{:.3} ms", m.gauging)),
        ("joints locked".to_owned(), format!("{} at most of the cranes' {}", m.locked, r.locked.1)),
        ("machines at LOD0 to LOD4".to_owned(), format!("{:?}, {} changes", r.held, r.changes)),
        ("gauges put on".to_owned(), r.attached.to_string()),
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
