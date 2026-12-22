//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::Bench;

use crate::demos::Demo;

/// Every bench, a demo each.
#[must_use]
pub fn benches() -> Vec<Bench> {
    Demo::ALL.iter().map(|d| Bench::new(d.label(), &[&format!("{:?}", d.key())])).collect()
}
