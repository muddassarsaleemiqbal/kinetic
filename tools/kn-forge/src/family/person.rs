//! The person's scenes P1 to P5 (`person.md` §5, plan 1.36): the person's share of a frame (controllers, the crowd
//! and the bodies' step) against its budget, and what happened on the site.

use kn_stress::person::PersonKind;
use kn_stress::person::bench::{determinism, measure};

use super::budget::Shape;
use super::{Family, Opts};
use crate::report::{Check, Line, Report, Trip};

/// A scene's four-hour run, for the gate's row S3.
fn hours(name: &str, scale: u32, want: &kn_stress::soak::Soak) -> Option<kn_stress::soak::Soaked> {
    kn_stress::person::bench::long_run(PersonKind::by_name(name)?, scale, want)
}

/// The person family.
pub const FAMILY: Family = Family {
    name: "person",
    about: "the person's scenes P1-P5: a site, moving platforms, a crowd, cabs, everything; three as played",
    scenes: || PersonKind::EVERY.iter().map(|k| k.name()).collect(),
    find: |s| PersonKind::by_name(s).map(PersonKind::name),
    // A person frame costs tens to hundreds of ms on the agents' machine before the speed phase: a short run by
    // default, after the workers have set off.
    defaults: |_| (120, 240),
    measure: run,
    soak: Some(hours),
    hashes,
    save,
};

fn save(name: &str, scale: u32, [before, after]: [u32; 2]) -> super::Saved {
    let kind = PersonKind::by_name(name)?;
    let r = kn_stress::person::round_trip(kind, scale, before, after)?;
    Some(r.map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)))
}

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = PersonKind::by_name(name)?;
    let m = measure(kind, o.scale, o.warm, o.frames)?;
    let b = kind.budget();
    let b = Shape { average: b.average, worst: b.worst, scaled: b.scaled, ratio: b.ratio };
    let t = m.tally;
    let mb = |x: Option<f64>| x.map_or_else(|| "?".to_owned(), |v| format!("{v:.0} MB"));
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines: {
            let mut lines = b.lines("person", o.scale, m.average, m.worst);
            lines.push(Line::faults("bodies not finite", u64::from(!m.finite)));
            lines
        },
        notes: vec![
            ("controllers average".to_owned(), format!("{:.3} ms", m.split.control)),
            ("bodies' step average".to_owned(), format!("{:.3} ms", m.split.physics)),
            ("crowd average".to_owned(), format!("{:.3} ms", m.split.crowd)),
            ("full bodies".to_owned(), t.full.to_string()),
            ("reduced and seated bodies".to_owned(), format!("{} and {}", t.reduced, t.seated)),
            ("laps and falls".to_owned(), format!("{} and {}", t.laps, t.falls)),
            ("crowd by level".to_owned(), format!("{:?}", t.crowd)),
            ("level changes".to_owned(), t.changes.to_string()),
            ("memory built, after".to_owned(), format!("{}, {}", mb(m.memory[0]), mb(m.memory[1]))),
            ("finite".to_owned(), m.finite.to_string()),
        ],
        hash: Some(format!("{:016x}", m.hash)),
        average: Some(m.average),
        ratio: Some(b.ratio),
        ..Report::default()
    })
}

fn hashes(name: &str, scale: u32, frames: u32) -> Vec<Check> {
    PersonKind::by_name(name).map_or_else(Vec::new, |kind| {
        let [one, ten] = determinism(kind, scale, frames);
        vec![Check::new(kind.name(), &[(1, one), (10, ten)])]
    })
}
