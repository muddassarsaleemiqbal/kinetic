//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use bevy::prelude::KeyCode;
use kn_shell::Bench;
use kn_stress::Kind;

use crate::sim::KEYS;

/// Every bench, a scene each.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let bench = |(key, kind): (&KeyCode, Kind)| {
        let bench = Bench::new(kind.name(), &[&format!("{key:?}")]);
        // The mast's arms, struck as they come down, roll by 40° to 90° between two pictures, each at its own steady rate, and the sun is
        // seen in a face of one for a picture.
        if matches!(kind, Kind::Collapse) { bench.sweeping() } else { bench }
    };
    KEYS.iter().zip(Kind::ALL).map(bench).collect()
}
