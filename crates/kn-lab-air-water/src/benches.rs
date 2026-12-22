//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::{Bench, round};
use kn_stress::air_water::AirWaterKind;

use crate::rig::STATIONS;

/// Every bench, its stations and its scenes.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let mut out = Vec::new();
    for (n, stations) in (1..=5).zip(STATIONS) {
        out.extend(Bench::stations(&format!("Digit{n}"), (1..=stations).map(|k| format!("{n}-station-{k}"))));
    }
    // The lab opens on its sixth bench, on the aircraft.
    let kinds = AirWaterKind::ALL;
    let next = |kind| kinds.iter().skip_while(|k| **k != kind).nth(1).or(kinds.first()).copied().unwrap_or(kind);
    out.extend(Bench::stations("Digit6", round(AirWaterKind::Aircraft, next).iter().map(|kind| format!("6-{kind:?}"))));
    out
}
