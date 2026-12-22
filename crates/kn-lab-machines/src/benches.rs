//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::{Bench, round};

use crate::sim::{DRIVE_STATIONS, ENGINE_STATIONS, Lab, MOTOR_STATIONS, STORAGE_STATIONS, after};

/// Every bench, its stations and its scenes.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let numbered = |n: usize, of: usize| (0..of).map(move |k| format!("{n}-station-{}", k + 1));
    let mut out = Bench::stations("Digit1", numbered(1, ENGINE_STATIONS));
    out.extend(Bench::stations(
        "Digit2",
        ["2-gensets", "2-standby", "2-yard", "2-searchlight", "2-express"].map(str::to_owned),
    ));
    out.extend(Bench::stations("Digit3", numbered(3, MOTOR_STATIONS)));
    out.extend(Bench::stations("Digit4", numbered(4, DRIVE_STATIONS)));
    out.extend(Bench::stations("Digit5", numbered(5, STORAGE_STATIONS)));
    let scenes = round(Lab::FIRST_SCENE, after).into_iter().map(|kind| format!("6-{kind:?}"));
    out.extend(Bench::stations("Digit6", scenes));
    out
}
