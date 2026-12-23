//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::Bench;
use kn_stress::air_water::AirWaterKind;

use crate::rig::STATIONS;

/// The helicopter that runs up on its legs: its blades go a metre a picture at their tips before they are a disc.
const RUN_UP: &str = "2-station-10";

/// Every bench, its stations and its scenes.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let mut out = Vec::new();
    for (n, stations) in (1..=5).zip(STATIONS) {
        out.extend(Bench::stations(&format!("Digit{n}"), (1..=stations).map(|k| format!("{n}-station-{k}"))));
    }
    out.extend(Bench::stations("Digit6", AirWaterKind::ALL.iter().map(|kind| format!("6-{kind:?}"))));
    out.into_iter().map(|b| if b.name == RUN_UP { b.sweeping() } else { b }).collect()
}
