//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::{Bench, round};
use kn_stress::traction::bench::car::Kind as Vehicle;
use kn_stress::traction::bench::corner::Bushes;
use kn_stress::traction::bench::flat::Specimen;

use crate::sim::{Garage, Kind, Station, Work};

/// The empty truck, whose test takes it past a row of cones so near and so fast that each goes 25 pixels between two pictures,
/// more than the cone is wide.
const PAST_CONES: &str = "2-empty";

/// Every bench, its stations and its scenes.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let mut out = Vec::new();
    let mut add = |n: u8, names: Vec<String>| {
        out.extend(Bench::stations(&format!("Digit{n}"), names.iter().map(|name| format!("{n}-{name}"))));
    };
    add(1, round(Specimen::default(), Specimen::next).iter().map(|s| format!("{s:?}")).collect());
    add(2, round(Garage::default().kind, Vehicle::next).iter().map(|s| format!("{s:?}")).collect());
    add(4, round(Work::default(), Work::next).iter().map(|s| format!("{s:?}")).collect());
    add(5, round(Station::Sway, Station::next).iter().map(|s| format!("{s:?}")).collect());
    add(6, round(Kind::Crawlers, Kind::next).iter().map(|s| format!("{s:?}")).collect());
    add(7, round(Bushes::default(), Bushes::next).iter().map(|s| format!("{s:?}")).collect());
    add(8, ["clay", "sand"].map(str::to_owned).to_vec());
    add(9, ["worked", "cold"].map(str::to_owned).to_vec());
    // Bench 3's two machines on loam, then the bulldozer in mud and on the hillside.
    for (name, keys) in [
        ("3-excavator", &["Digit3"][..]),
        ("3-dozer", &["Digit3", "Tab"]),
        ("3-mud", &["Digit3", "Tab", "KeyG"]),
        ("3-slope", &["Digit3", "Tab", "KeyG", "KeyG"]),
    ] {
        out.push(Bench::new(name, keys));
    }
    // Bench 2's other tests, with its first vehicle.
    for (presses, name) in (1..)
        .zip(["skidpad", "brake", "slope", "ferry", "loose", "rusty", "start", "kerb", "frost", "flat", "tow", "free"])
    {
        let keys: Vec<&str> = core::iter::once("Digit2").chain(core::iter::repeat_n("KeyT", presses)).collect();
        out.push(Bench::new(format!("2-{name}"), &keys));
    }
    // Its articulated truck's own three.
    for (presses, name) in [(5, "fold"), (6, "lines"), (7, "turn")] {
        let tab = core::iter::repeat_n("Tab", 7);
        let keys: Vec<&str> =
            core::iter::once("Digit2").chain(tab).chain(core::iter::repeat_n("KeyT", presses)).collect();
        out.push(Bench::new(format!("2-{name}"), &keys));
    }
    out.into_iter().map(|b| if b.name == PAST_CONES { b.sweeping() } else { b }).collect()
}
