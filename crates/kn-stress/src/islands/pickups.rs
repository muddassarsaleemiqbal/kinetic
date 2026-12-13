//! Scene B (pickups) both ways: its rigs as islands and on one stage as today. Each rig here draws its harness and
//! its switching from a random source of its own, so a rig does the same on its own stage as on a shared one (the
//! scene as built shares one source among its rigs, in order).

use super::run::{self, Report};
use crate::archipelago::{Island, Movable};
use crate::scenes::machine::coupled_world;
use crate::scenes::pickups::{One, rigs};
use crate::stage::Stage;

/// `k × 100` rigs `spacing` apart from `seed`, each starting on its own stage as an island, stepped `frames` frames.
#[must_use]
pub fn apart(k: u32, frames: u32, seed: u64, spacing: f64) -> Report {
    let islands: Vec<Island> = (0..rigs(k))
        .filter_map(|r| {
            let mut stage = Stage::new(coupled_world());
            let one = One::add(&mut stage, r, k, seed, spacing)?;
            Some(Island::new(stage, {
                let p: Box<dyn Movable> = Box::new(one);
                vec![p]
            }))
        })
        .collect();
    run::apart(islands, frames)
}

/// The same rigs on one stage, as today.
#[must_use]
pub fn together(k: u32, frames: u32, seed: u64, spacing: f64) -> Report {
    let mut stage = Stage::new(coupled_world());
    let (mut parts, mut ranges) = (Vec::new(), Vec::new());
    for r in 0..rigs(k) {
        let before = stage.world.bodies().count();
        if let Some(one) = One::add(&mut stage, r, k, seed, spacing) {
            parts.push(one);
            ranges.push(before..stage.world.bodies().count());
        }
    }
    run::together(stage, parts, ranges, frames)
}
