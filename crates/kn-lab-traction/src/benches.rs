//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::{Bench, round};
use kn_stress::traction::bench::car::Kind as Vehicle;
use kn_stress::traction::bench::flat::Specimen;

use crate::sim::{Garage, Kind, Station, Work};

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
    // Bench 2's other tests, with its first vehicle.
    for (presses, name) in (1..).zip(["skidpad", "brake", "slope", "free"]) {
        let keys: Vec<&str> = core::iter::once("Digit2").chain(core::iter::repeat_n("KeyT", presses)).collect();
        out.push(Bench::new(format!("2-{name}"), &keys));
    }
    out
}
