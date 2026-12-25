//! The pass: plan every awake block in parallel, make the blocks the flows reach, then let every touched block
//! gather its new ticks in parallel. Only whole ticks move, so the total is exact.

use std::sync::LazyLock;

use rayon::prelude::*;

use kn_terrain_soil::{Ledger, SoilKind};

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, DIRS};
use crate::loose::{BLOCK_AREA, LooseBlock};
use crate::relax::plan::{Plan, plan_block};
use crate::spread::least;
use crate::world::World;

/// Runs one relaxation pass over the awake blocks and returns how many cells flowed.
pub fn relax_pass(world: &mut World) -> usize {
    if world.active.is_empty() {
        return 0;
    }
    let plans: Vec<Plan> = {
        let w: &World = world;
        w.active.par_iter().with_min_len(least(w.active.len(), 80)).map(|&k| plan_block(w, k)).collect()
    };
    let flowed = plans.iter().map(|p| p.moving.iter().map(|w| w.count_ones()).sum::<u32>()).sum::<u32>();
    // Make every block a flow reaches, and the patches around it, before anything is written.
    let mut touched: Vec<BlockKey> = Vec::new();
    // A block nothing flows in any more is written once, to put its cells down as resting: asleep, they start again only on a slope that starts one.
    let stirs =
        |(_, p): &(usize, &Plan)| !p.flows.is_empty() || world.loose.get(p.key).is_some_and(|b| b.flowing() != [0; 4]);
    let stirring: Vec<(usize, &Plan)> = plans.iter().enumerate().filter(stirs).collect();
    let mut lands = vec![0u128; plans.len()];
    for (n, p) in stirring {
        touched.push(p.key);
        let mut made = 0u128;
        let o = p.key.origin();
        for f in &p.flows {
            // A face may have leant on what goes.
            world.sunk(CellPos::new(o.x + local(f.from % 16), o.z + local(f.from / 16)));
            // One look for all the flows that land in the same part of a block.
            let part =
                LANDS.get(f.from).and_then(|from| from.get(f.dir)).map_or(0, |&(place, cell)| 1 << part(place, cell));
            if made & part != 0 {
                continue;
            }
            made |= part;
            let to = target(p.key, f.from, f.dir);
            world.make_near(to);
            let key = BlockKey::of(to);
            let _ = world.loose.get_or_insert_with(key, LooseBlock::new);
            if touched.last() != Some(&key) {
                touched.push(key);
            }
        }
        if let Some(lands) = lands.get_mut(n) {
            *lands = made;
        }
    }
    touched.sort_unstable();
    touched.dedup();
    let outcomes = world.loose.par_pick_mut(&touched, 40, |key, block| gather(key, block, (&plans, &lands)));
    // Settle the bookkeeping in key order: overflow, the next pass's awake set, and empty blocks.
    let mut next: Vec<BlockKey> = Vec::new();
    for (&key, outcome) in touched.iter().zip(outcomes) {
        let Some((mut spill, awake)) = outcome else {
            continue;
        };
        let _ = world.overflow.absorb(&mut spill);
        let round = (-1..=1).flat_map(|dz| (-1..=1).map(move |dx| (dx, dz))).enumerate();
        next.extend(round.filter(|(n, _)| awake >> n & 1 == 1).map(|(_, (dx, dz))| key.offset(dx, dz)));
    }
    for &key in &touched {
        if world.loose.get(key).is_some_and(LooseBlock::is_empty) {
            let _ = world.loose.remove(key);
        }
    }
    next.retain(|&k| world.loose.contains(k));
    next.sort_unstable();
    next.dedup();
    world.active = next;
    usize::try_from(flowed).unwrap_or(usize::MAX)
}

/// Where a flow lands from each cell of its block in each of [`DIRS`]: which of the nine blocks round its own, row by row, and which cell of that.
static LANDS: LazyLock<[[(u8, u8); 8]; BLOCK_AREA]> = LazyLock::new(|| {
    let own = BlockKey::of(CellPos::new(0, 0));
    core::array::from_fn(|from| {
        core::array::from_fn(|dir| {
            let to = target(own, from, dir);
            let place = 3 * (to.z.div_euclid(BLOCK_CELLS) + 1) + to.x.div_euclid(BLOCK_CELLS) + 1;
            (u8::try_from(place).unwrap_or(0), u8::try_from(to.in_block()).unwrap_or(0))
        })
    })
});

/// Which part of the nine blocks round a flow's own its `cell` in block `place` lies in: a block has nine, those along its edges as wide as the seam
/// ([`World::make_near`]), so that all of one part's cells have the same patches near.
fn part(place: u8, cell: u8) -> u8 {
    let edge = |n: u8| u8::from(n >= 4) + u8::from(n >= 12);
    9 * place + 3 * edge(cell / 16) + edge(cell % 16)
}

/// The cell a flow lands on.
fn target(key: BlockKey, from: usize, dir: usize) -> CellPos {
    let o = key.origin();
    let (lx, lz) = (local(from % 16), local(from / 16));
    let d = DIRS.get(dir).copied().unwrap_or(DIRS[0]);
    CellPos::new(o.x + lx + d.dx, o.z + lz + d.dz)
}

/// Block `key`'s new ticks: its own less what leaves, plus what its own and its eight neighbours' flows bring, each of `plans` with the [`part`]s its
/// flows land in, a bit each.
/// Returns the ticks no cell could hold, and which of the nine blocks round it something moved in or beside ([`beside`]): they stay awake.
fn gather(key: BlockKey, block: &mut LooseBlock, (plans, lands): (&[Plan], &[u128])) -> (Ledger, u16) {
    // The cells soil leaves or comes to, as they are first met; the rest stay as they are.
    let mut met: Vec<(usize, [u64; 8])> = Vec::with_capacity(BLOCK_AREA);
    let mut places = [u16::MAX; BLOCK_AREA];
    let mut count = |i: usize, f: fn(&mut u64, u64), ticks: &[u32; 8]| {
        let Some(place) = places.get_mut(i) else { return };
        if *place == u16::MAX {
            *place = u16::try_from(met.len()).unwrap_or(u16::MAX);
            met.push((i, block.cell(i).map(u64::from)));
        }
        let Some((_, cell)) = met.get_mut(usize::from(*place)) else { return };
        for (n, &t) in cell.iter_mut().zip(ticks) {
            f(n, u64::from(t));
        }
    };
    let own = find(plans, key).map(|(_, p)| p);
    for f in own.iter().flat_map(|p| &p.flows) {
        count(f.from, |n, t| *n = n.saturating_sub(t), &f.ticks);
    }
    for (n, (dx, dz)) in (0u8..).zip((-1..=1).flat_map(|dz| (-1..=1).map(move |dx| (dx, dz)))) {
        // Seen from the block they come from, this one lies the other way.
        let here = 8 - n;
        let Some((_, p)) = find(plans, key.offset(dx, dz))
            .filter(|&(i, _)| lands.get(i).is_some_and(|parts| parts >> (9 * here) & 0x1ff != 0))
        else {
            continue;
        };
        for f in &p.flows {
            let lands = LANDS.get(f.from).and_then(|from| from.get(f.dir));
            if let Some((_, to)) = lands.filter(|(place, _)| *place == here) {
                count(usize::from(*to), |n, t| *n += t, &f.ticks);
            }
        }
    }
    let mut spill = Ledger::new();
    let mut awake = 0;
    for (i, c) in met {
        awake |= beside(i);
        let mut value = [0u32; 8];
        for ((v, n), k) in value.iter_mut().zip(c).zip(SoilKind::ALL) {
            *v = u32::try_from(n).unwrap_or(u32::MAX);
            let _ = spill.add(k, n.saturating_sub(u64::from(*v)));
        }
        block.set_cell(i, value);
    }
    if let Some(p) = own {
        block.set_flowing(p.moving);
    }
    (spill, if block.flowing() == [0; 4] { awake } else { awake | OWN })
}

/// The block itself, among the nine round it, row by row.
const OWN: u16 = 1 << 4;

/// Which of the nine blocks round a cell's own, row by row, a bit each, hold cell `i` or one next to it: whose soil its height matters to.
fn beside(i: usize) -> u16 {
    let near = |n: usize| match n {
        0 => 0b011,
        15 => 0b110,
        _ => 0b010,
    };
    let (row, rows) = (near(i % 16), near(i / 16));
    (0..3).filter(|z| rows >> z & 1 == 1).fold(0, |out, z| out | row << (3 * z))
}

/// The plan for `key` and which it is, if it was awake.
fn find(plans: &[Plan], key: BlockKey) -> Option<(usize, &Plan)> {
    plans.binary_search_by(|p| p.key.cmp(&key)).ok().and_then(|i| Some((i, plans.get(i)?)))
}

/// A cell's column or row in its block, `0..16`.
fn local(i: usize) -> i64 {
    i64::try_from(i).unwrap_or(0).rem_euclid(BLOCK_CELLS)
}
