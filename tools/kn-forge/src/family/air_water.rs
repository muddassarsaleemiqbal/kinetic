//! Air and water's scenes AW1 to AW6 (`air-water.md` §5, plan 1.24): the air-and-water share of a frame against its
//! budget.

use kn_stress::air_water::AirWaterKind;
use kn_stress::air_water::bench::{determinism, measure};

use super::budget::Shape;
use super::{Family, Opts};
use crate::report::{Check, Report, Trip};

/// A scene's four-hour run, for the gate's row S3.
fn hours(name: &str, scale: u32, want: &kn_stress::soak::Soak) -> Option<kn_stress::soak::Soaked> {
    kn_stress::air_water::bench::soak(AirWaterKind::by_name(name)?, scale, want)
}

/// The air-and-water family.
pub const FAMILY: Family = Family {
    name: "air-water",
    about: "air and water's scenes AW1-AW6: boats, a ship, helicopters, vehicles, aircraft, the coast",
    scenes: || AirWaterKind::ALL.iter().map(|k| k.name()).collect(),
    find: |s| AirWaterKind::by_name(s).map(AirWaterKind::name),
    defaults: |_| (600, 60),
    measure: run,
    soak: Some(hours),
    hashes,
    save,
};

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = AirWaterKind::by_name(name)?;
    let m = measure(kind, o.scale, o.warm, o.frames)?;
    let b = kind.budget();
    let b = Shape { average: b.average, worst: b.worst, scaled: b.scaled, ratio: b.ratio };
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines: b.lines("air and water", o.scale, m.average, m.worst),
        notes: vec![
            ("physics average".to_owned(), format!("{:.3} ms", m.physics)),
            ("whole worst".to_owned(), format!("{:.3} ms", m.total_worst)),
            ("worst re-split after a break".to_owned(), format!("{:.3} ms", m.edit)),
            ("height, speed".to_owned(), format!("{:.2} m, {:.2} m/s", m.height, m.speed)),
            ("flooded, awash".to_owned(), format!("{:.3} m3, {} craft", m.flooded, m.awash)),
        ],
        hash: Some(format!("{:016x}", m.hash)),
        average: Some(m.average),
        ratio: Some(b.ratio),
        ..Report::default()
    })
}

fn hashes(name: &str, scale: u32, frames: u32) -> Vec<Check> {
    AirWaterKind::by_name(name).map_or_else(Vec::new, |kind| {
        let [one, ten] = determinism(kind, scale, frames);
        vec![Check::new(kind.name(), &[(1, one), (10, ten)])]
    })
}

fn save(name: &str, scale: u32, [before, after]: [u32; 2]) -> super::Saved {
    let kind = AirWaterKind::by_name(name)?;
    Some(
        kn_stress::air_water::round_trip(kind, scale, before, after)
            .map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)),
    )
}
