//! Scene B (fleet): twenty of scene A's machines working at once, 30 m apart; and scene F: one machine, the twenty,
//! the harness (C), the grid (D) and the hydraulics (E) on one stage at 240 Hz.

use kn_math::DVec3;

use crate::composite::{Composite, Part};
use crate::scenes::grid::Grid;
use crate::scenes::harness::Harness;
use crate::scenes::hydraulics;
use crate::scenes::machine::{Worked, coupled_world};
use crate::{DT_COUPLED, Stage};

/// Machines in the fleet at scale 1, and their spacing, m.
const MACHINES: u32 = 20;
const SPACING: f64 = 30.0;

/// Adds `n` machines of scale 1 in rows of five, from `first`'s collision group on, starting `z0` metres along z.
fn machines(stage: &mut Stage, parts: &mut Vec<Box<dyn Part>>, n: u32, z0: f64, first: u32, seed: u64) {
    for m in 0..n {
        let origin = DVec3::new(f64::from(m % 5) * SPACING, 0.0, z0 + f64::from(m / 5) * SPACING);
        if let Some(w) = Worked::add(stage, origin, 1, first + m, seed.wrapping_add(u64::from(m))) {
            parts.push(Box::new(w));
        }
    }
}

/// Scene B (fleet) at scale `k`: `20 k` machines.
#[must_use]
pub fn fleet(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world(), DT_COUPLED);
    let mut parts = Vec::new();
    machines(&mut stage, &mut parts, MACHINES * k.max(1), 0.0, 1, seed);
    Composite::new(stage, parts, 4)
}

/// Scene F at scale `k`: every other scene's parts at scale `k` on one stage (the machines of A and B at scale 1,
/// `1 + 20 k` of them).
#[must_use]
pub fn everything(k: u32, seed: u64) -> Composite {
    let k = k.max(1);
    let mut stage = Stage::new(coupled_world(), DT_COUPLED);
    let mut parts: Vec<Box<dyn Part>> = Vec::new();
    machines(&mut stage, &mut parts, 1 + MACHINES * k, 0.0, 1, seed);
    parts.push(Box::new(Harness::add(&mut stage, k, seed)));
    parts.push(Box::new(Grid::add(&mut stage, k, seed)));
    // West of the machines, clear of them.
    if let Some(r) = hydraulics::build(&mut stage, DVec3::new(-60.0, 0.0, 0.0), k, seed) {
        parts.push(Box::new(r));
    }
    Composite::new(stage, parts, 4)
}
