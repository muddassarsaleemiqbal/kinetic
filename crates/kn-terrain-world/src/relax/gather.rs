//! The pass: plan every awake block in parallel, make the blocks the flows reach, then let every touched block
//! gather its new ticks in parallel. Only whole ticks move, so the total is exact.

use rayon::prelude::*;

use kn_terrain_soil::{Ledger, SoilKind};

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, DIRS};
use crate::loose::{BLOCK_AREA, LooseBlock};
use crate::relax::plan::{Plan, plan_block};
use crate::world::World;

/// Runs one relaxation pass over the awake blocks and returns how many cells flowed.
pub fn relax_pass(world: &mut World) -> usize {
    if world.active.is_empty() {
        return 0;
    }
    let plans: Vec<Plan> = {
        let w: &World = world;
        w.active.par_iter().map(|&k| plan_block(w, k)).collect()
    };
    let flowed = plans.iter().map(|p| p.moving.iter().filter(|&&m| m).count()).sum();
    // Make every block a flow reaches, and the patches around it, before anything is written.
    let mut touched: Vec<BlockKey> = Vec::new();
    for p in plans.iter().filter(|p| !p.flows.is_empty()) {
        touched.push(p.key);
        for f in &p.flows {
            let to = target(p.key, f.from, f.dir);
            world.make_near(to);
            let key = BlockKey::of(to);
            let _ = world.loose.get_or_insert_with(key, LooseBlock::new);
            touched.push(key);
        }
    }
    touched.sort_unstable();
    touched.dedup();
    let outcomes = world.loose.par_map_mut(|key, block| {
        if touched.binary_search(&key).is_ok() { Some(gather(key, block, &plans)) } else { None }
    });
    // Settle the bookkeeping in key order: overflow, the next pass's awake set, and empty blocks.
    let keys: Vec<BlockKey> = world.loose.keys().collect();
    let mut next: Vec<BlockKey> = Vec::new();
    for (key, outcome) in keys.iter().zip(outcomes) {
        let Some((spill, keep_awake)) = outcome else {
            continue;
        };
        let mut spill = spill;
        let _ = world.overflow.absorb(&mut spill);
        if keep_awake {
            next.extend((-1..=1).flat_map(|dz| (-1..=1).map(move |dx| key.offset(dx, dz))));
        }
    }
    world.loose.retain(|k, b| touched.binary_search(&k).is_err() || !b.is_empty());
    next.retain(|&k| world.loose.contains(k));
    next.sort_unstable();
    next.dedup();
    world.active = next;
    flowed
}

/// The cell a flow lands on.
fn target(key: BlockKey, from: usize, dir: usize) -> CellPos {
    let o = key.origin();
    let (lx, lz) = (local(from % 16), local(from / 16));
    let d = DIRS.get(dir).copied().unwrap_or(DIRS[0]);
    CellPos::new(o.x + lx + d.dx, o.z + lz + d.dz)
}

/// Block `key`'s new ticks: its own less what leaves, plus what its own and its eight neighbours' flows bring.
/// Returns the ticks no cell could hold, and whether it should stay awake (something moved).
fn gather(key: BlockKey, block: &mut LooseBlock, plans: &[Plan]) -> (Ledger, bool) {
    let mut cells: Vec<[u64; 8]> = (0..BLOCK_AREA).map(|i| block.cell(i).map(u64::from)).collect();
    let own = find(plans, key);
    let mut moved = false;
    if let Some(p) = own {
        for f in &p.flows {
            if let Some(c) = cells.get_mut(f.from) {
                for (n, &t) in c.iter_mut().zip(&f.ticks) {
                    *n = n.saturating_sub(u64::from(t));
                }
                moved = true;
            }
        }
    }
    for dz in -1..=1 {
        for dx in -1..=1 {
            let Some(p) = find(plans, key.offset(dx, dz)) else {
                continue;
            };
            for f in &p.flows {
                let to = target(p.key, f.from, f.dir);
                if BlockKey::of(to) != key {
                    continue;
                }
                if let Some(c) = cells.get_mut(to.in_block()) {
                    for (n, &t) in c.iter_mut().zip(&f.ticks) {
                        *n += u64::from(t);
                    }
                    moved = true;
                }
            }
        }
    }
    let mut spill = Ledger::new();
    for (i, c) in cells.iter().enumerate() {
        let mut value = [0u32; 8];
        for ((v, &n), k) in value.iter_mut().zip(c).zip(SoilKind::ALL) {
            *v = u32::try_from(n).unwrap_or(u32::MAX);
            let _ = spill.add(k, n.saturating_sub(u64::from(*v)));
        }
        block.set_cell(i, value);
    }
    if let Some(p) = own {
        for (i, &m) in p.moving.iter().enumerate() {
            block.set_moving(i, m);
        }
    }
    let any_moving = (0..BLOCK_AREA).any(|i| block.moving(i));
    (spill, moved || any_moving)
}

/// The plan for `key`, if it was awake.
fn find(plans: &[Plan], key: BlockKey) -> Option<&Plan> {
    plans.binary_search_by(|p| p.key.cmp(&key)).ok().and_then(|i| plans.get(i))
}

/// A cell's column or row in its block, `0..16`.
fn local(i: usize) -> i64 {
    i64::try_from(i).unwrap_or(0).rem_euclid(BLOCK_CELLS)
}
