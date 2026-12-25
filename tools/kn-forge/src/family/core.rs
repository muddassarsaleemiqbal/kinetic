//! The core gate's monster scenes A to I (plan §17.2, budgets §17.3): physics, networks and their coupling, by the
//! core bench's own measure and verdict (`just stress`), from a seed.

use kn_stress::Kind;
use kn_stress::bench::{Run, determinism, measure, verdict};

use super::{Family, Opts};
use crate::report::{Check, Line, Measure, Report, Trip};

/// The core gate's family.
pub const FAMILY: Family = Family {
    name: "core",
    about: "the core gate's scenes A-I: machines, fleets, harnesses, grids, hydraulics, collapse, pile, vehicle; J, the x100 tier's town",
    scenes: || Kind::ALL.iter().chain(&[Kind::Town]).map(|k| k.name()).collect(),
    find: |s| Kind::by_name(s).map(Kind::name),
    defaults: |_| (600, 0),
    measure: run,
    soak: Some(hours),
    hashes,
    save,
};

/// A scene's four-hour run, for the gate's row S3.
fn hours(name: &str, scale: u32, want: &kn_stress::soak::Soak) -> Option<kn_stress::soak::Soaked> {
    Some(kn_stress::bench::soak(Kind::by_name(name)?, scale, 0, want))
}

/// World steps in a 60 fps frame at the coupled step (240 Hz), for the thread check's length.
const STEPS_PER_FRAME: u32 = 4;

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = Kind::by_name(name)?;
    let m = measure(kind, o.scale, o.seed, Run { frames: o.frames, cap_s: o.cap_s, warm: o.warm });
    let lines = verdict(kind, &m)
        .into_iter()
        .map(|l| {
            if l.what == "faults" {
                Line { what: l.what, value: l.value, limit: Some(l.limit), measure: Measure::Faults }
            } else {
                Line::time(&l.what, l.value, Some(l.limit))
            }
        })
        .collect();
    let [bodies, joints, loops, nodes, elements, networks] = m.size;
    let mut notes = vec![
        (
            "size".to_owned(),
            format!(
                "{bodies} bodies, {joints} joints ({loops} loops), {nodes} nodes and {elements} elements in {networks} \
                 networks"
            ),
        ),
        ("built, first frame".to_owned(), format!("{:.0} ms, {:.1} ms", m.build_ms, m.first_ms)),
        (
            "split: physics, networks, coupling, controls".to_owned(),
            format!("{:.3}, {:.3}, {:.3}, {:.3} ms", m.split_ms[0], m.split_ms[1], m.split_ms[2], m.split_ms[3]),
        ),
    ];
    if m.capped {
        notes.push(("capped".to_owned(), format!("stopped by the {:.0} s cap", o.cap_s)));
    }
    if !m.status.is_empty() {
        notes.push(("status".to_owned(), m.status.clone()));
    }
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: m.frames,
        warm: o.warm,
        lines,
        notes,
        hash: Some(m.hash.clone()),
        ..Report::default()
    })
}

fn hashes(name: &str, scale: u32, frames: u32) -> Vec<Check> {
    Kind::by_name(name).map_or_else(Vec::new, |kind| {
        let steps = frames.saturating_mul(STEPS_PER_FRAME);
        // Read before the scene runs: a world's step can leave this thread in a pool of one (`crate::contain`).
        let threads = rayon::current_num_threads();
        // The core gate's scenes are built from a seed; its bench checks seed 1.
        let (wide, one) = determinism(kind, scale, 1, steps);
        let hex = |s: &str| u64::from_str_radix(s, 16).ok();
        vec![Check::new(kind.name(), &[(1, one.as_deref().and_then(hex)), (threads, hex(&wide))])]
    })
}

fn save(name: &str, scale: u32, [before, after]: [u32; 2]) -> super::Saved {
    let kind = Kind::by_name(name)?;
    let steps = |frames: u32| frames.saturating_mul(STEPS_PER_FRAME);
    // The core gate's save check (plan 1.06), from seed 1 as its bench's.
    Some(
        kn_stress::save::round_trip(kind, scale, 1, steps(before), steps(after))
            .map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)),
    )
}
