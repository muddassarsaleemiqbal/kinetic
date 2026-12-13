//! Scene B (the fleet) both ways: its machines as islands and on one stage as today.

use kn_math::DVec3;

use super::run::{self, Report};
use crate::archipelago::{Island, Movable};
use crate::scenes::machine::{Worked, coupled_world};
use crate::stage::Stage;

/// The fleet's spacing, m (`scenes::fleet`).
pub const SPACING: f64 = 30.0;

/// Machine `m`'s origin, in rows of five `spacing` apart (`scenes::fleet`).
fn origin(m: u32, spacing: f64) -> DVec3 {
    DVec3::new(f64::from(m % 5) * spacing, 0.0, f64::from(m / 5) * spacing)
}

/// `n` machines `spacing` apart from `seed` (machine `m` from `seed + m`, in collision group `1 + m`, as scene B
/// builds them), each starting on its own stage as an island, stepped `frames` frames, each island's frame one task.
#[must_use]
pub fn apart(n: u32, frames: u32, seed: u64, spacing: f64) -> Report {
    let islands: Vec<Island> = (0..n)
        .filter_map(|m| {
            let mut stage = Stage::new(coupled_world());
            let part = Worked::add(&mut stage, origin(m, spacing), 1, 1 + m, seed.wrapping_add(u64::from(m)))?;
            Some(Island::new(stage, {
                let p: Box<dyn Movable> = Box::new(part);
                vec![p]
            }))
        })
        .collect();
    run::apart(islands, frames)
}

/// The same `n` machines on one stage, as scene B steps them today.
#[must_use]
pub fn together(n: u32, frames: u32, seed: u64, spacing: f64) -> Report {
    let mut stage = Stage::new(coupled_world());
    let mut parts = Vec::new();
    let mut ranges = Vec::new();
    for m in 0..n {
        let before = stage.world.bodies().count();
        if let Some(w) = Worked::add(&mut stage, origin(m, spacing), 1, 1 + m, seed.wrapping_add(u64::from(m))) {
            parts.push(w);
            ranges.push(before..stage.world.bodies().count());
        }
    }
    run::together(stage, parts, ranges, frames)
}
