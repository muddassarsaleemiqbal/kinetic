//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::{Bench, round};
use kn_stress::damage::{Stand, Station};

use crate::sim::{FIRST, next};

/// Every bench, its stations and its scenes.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let mut out = Bench::stations("Digit1", round(Station::Bend, Station::next).iter().map(|s| format!("1-{s:?}")));
    out.extend(Bench::stations("Digit2", ["2-crash-rig", "2-sled", "2-wreck"].map(str::to_owned)));
    let posts: [(&str, &[&'static str]); 3] = [
        ("2-crash-middle", &["Digit2", "KeyP"]),
        ("2-crash-rail", &["Digit2", "KeyP", "KeyP"]),
        ("2-crash-corner", &["Digit2", "KeyP", "KeyP", "KeyP"]),
    ];
    out.extend(posts.map(|(name, keys)| Bench::new(name, keys)));
    out.push(Bench::new("3-fatigue-rig", &["Digit3"]));
    out.extend(Bench::stations("Digit4", round(Stand::Brakes, Stand::next).iter().map(|s| format!("4-{s:?}"))));
    out.extend(Bench::stations("Digit5", ["5-fire-bay", "5-fire-yard", "5-meadow"].map(str::to_owned)));
    out.push(Bench::new("5-meadow-spruces", &["Digit5", "Tab", "Tab", "KeyT"]));
    out.extend(Bench::stations("Digit6", round(FIRST, next).iter().map(|kind| format!("6-{kind:?}"))));
    out.extend(Bench::stations(
        "Digit7",
        ["7-worn-yard", "7-crane", "7-forklift", "7-telehandler", "7-tanker", "7-shutter", "7-hose", "7-pole"]
            .map(str::to_owned),
    ));
    out
}
