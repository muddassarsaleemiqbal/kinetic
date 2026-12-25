//! Weather's scenes W1 to W5 (`weather.md` §5, plan 1.32): the weather's share of a frame against its budget, and
//! what the storm did.

use kn_stress::weather::WeatherKind;
use kn_stress::weather::bench::{determinism, measure};

use super::budget::Shape;
use super::{Family, Opts};
use crate::report::{Check, Report, Trip};

/// A scene's four-hour run, for the gate's row S3.
fn hours(name: &str, scale: u32, want: &kn_stress::soak::Soak) -> Option<kn_stress::soak::Soaked> {
    Some(kn_stress::weather::bench::soak(WeatherKind::by_name(name)?, scale, want))
}

/// The weather family.
pub const FAMILY: Family = Family {
    name: "weather",
    about: "weather's scenes W1-W5: a front, a blizzard, lightning, a time skip, everything",
    scenes: || WeatherKind::ALL.iter().map(|k| k.name()).collect(),
    find: |s| WeatherKind::by_name(s).map(WeatherKind::name),
    defaults: |_| (600, 60),
    measure: run,
    soak: Some(hours),
    hashes,
    save,
};

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = WeatherKind::by_name(name)?;
    let m = measure(kind, o.scale, o.warm, o.frames);
    let b = kind.budget();
    let b = Shape { average: b.average, worst: b.worst, scaled: b.scaled, ratio: b.ratio };
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines: b.lines("weather", o.scale, m.average, m.worst),
        notes: vec![
            ("physics average".to_owned(), format!("{:.3} ms", m.physics)),
            ("terrain average".to_owned(), format!("{:.3} ms", m.terrain)),
            ("networks average".to_owned(), format!("{:.3} ms", m.grid)),
            ("offshore average".to_owned(), format!("{:.3} ms", m.offshore)),
            ("whole worst".to_owned(), format!("{:.3} ms", m.total_worst)),
            ("breaker trips".to_owned(), m.trips.to_string()),
            ("highest boom-tip wind".to_owned(), format!("{:.2} m/s", m.gust)),
            ("lightning".to_owned(), format!("{:?}", m.tally)),
        ],
        hash: Some(format!("{:016x}", m.hash)),
        average: Some(m.average),
        ratio: Some(b.ratio),
        ..Report::default()
    })
}

fn hashes(name: &str, scale: u32, frames: u32) -> Vec<Check> {
    WeatherKind::by_name(name).map_or_else(Vec::new, |kind| {
        let [one, ten] = determinism(kind, scale, frames);
        vec![Check::new(kind.name(), &[(1, one), (10, ten)])]
    })
}

fn save(name: &str, scale: u32, [before, after]: [u32; 2]) -> super::Saved {
    let kind = WeatherKind::by_name(name)?;
    Some(
        kn_stress::weather::round_trip(kind, scale, before, after)
            .map(|r| Trip::new(r.bytes, [before, after], r.saved, r.after)),
    )
}
