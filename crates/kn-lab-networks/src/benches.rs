//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::Bench;

/// Every bench, side by side.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let named = |(n, name): (u8, &str)| Bench::new(format!("{n}-{name}"), &[&format!("Digit{n}")]);
    let seen_through = Bench::new("flow-view", &["Digit1", "KeyV"]);
    (1..).zip(["dc", "ac", "hydraulics", "thermal"]).map(named).chain([seen_through]).collect()
}
