//! The pass: plan every awake block in parallel, make the blocks the flows reach, then let every touched block
//! gather its new ticks in parallel. Only whole ticks move, so the total is exact.

use std::sync::LazyLock;

use rayon::prelude::*;

use kn_terrain_soil::{Ledger, SoilKind};

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, DIRS};
use crate::loose::{BLOCK_AREA, LooseBlock};
use crate::relax::plan::{Plan, plan_block};
use crate::spread::{least, most};
use crate::world::World;

/// Runs one relaxation pass over the awake blocks and returns how many cells flowed.
pub fn relax_pass(world: &mut World) -> usize {
    if world.active.is_empty() {
        return 0;
    }
    let plans: Vec<Plan> = {
        let w: &World = world;
        let least = least(w.active.len(), 12);
        let each = w.active.par_iter().with_min_len(least).with_max_len(most(w.active.len(), least));
        each.map(|&k| plan_block(w, k)).collect()
    };
    let flowed = plans.iter().map(|p| p.moving.iter().map(|w| w.count_ones()).sum::<u32>()).sum::<u32>();
    // Make every block a flow reaches, and the patches around it, before anything is written.
    let mut touched: Vec<BlockKey> = Vec::new();
    // A block nothing flows in any more is written once, to put its cells down as resting: asleep, they start again only on a slope that starts one.
    let stirs = |p: &&Plan| !p.flows.is_empty() || world.loose.get(p.key).is_some_and(|b| b.flowing() != [0; 4]);
    let stirring: Vec<&Plan> = plans.iter().filter(stirs).collect();
    for p in stirring {
        touched.push(p.key);
        // A face may have leant on what goes.
        world.sunk_in(p.key, &p.moving);
        // One look for all the flows that land in the same part of a block.
        let mut lands = p.lands;
        while lands != 0 {
            let to = within(p.key, lands.trailing_zeros());
            lands &= lands - 1;
            world.make_near(to);
            let key = BlockKey::of(to);
            let _ = world.loose.get_or_insert_with(key, LooseBlock::new);
            if touched.last() != Some(&key) {
                touched.push(key);
            }
        }
    }
    touched.sort_unstable();
    touched.dedup();
    let outcomes = world.loose.par_pick_mut(&touched, 40, |key, block| gather(key, block, &plans));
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
pub(super) static LANDS: LazyLock<[[(u8, u8); 8]; BLOCK_AREA]> = LazyLock::new(|| {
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
pub(super) fn part(place: u8, cell: u8) -> u8 {
    let edge = |n: u8| u8::from(n >= 4) + u8::from(n >= 12);
    9 * place + 3 * edge(cell / 16) + edge(cell % 16)
}

/// A cell in [`part`] `part` of the nine blocks round `key`.
pub(super) fn within(key: BlockKey, part: u32) -> CellPos {
    let (o, part) = (key.origin(), i64::from(part));
    let (place, own) = (part / 9, part % 9);
    // An edge's first cell, or one in the middle, or the other edge's last.
    let at = |blocks: i64, third: i64| (blocks - 1) * BLOCK_CELLS + third * (BLOCK_CELLS - 1) / 2;
    CellPos::new(o.x + at(place % 3, own % 3), o.z + at(place / 3, own / 3))
}

/// The cell a flow lands on.
fn target(key: BlockKey, from: usize, dir: usize) -> CellPos {
    let o = key.origin();
    let (lx, lz) = (local(from % 16), local(from / 16));
    let d = DIRS.get(dir).copied().unwrap_or(DIRS[0]);
    CellPos::new(o.x + lx + d.dx, o.z + lz + d.dz)
}

/// Block `key`'s new ticks: its own less what leaves, plus what its own and its eight neighbours' flows bring, in `plans`.
/// Returns the ticks no cell could hold, and which of the nine blocks round it something moved in or beside ([`beside`]): they stay awake.
fn gather(key: BlockKey, block: &mut LooseBlock, plans: &[Plan]) -> (Ledger, u16) {
    let mut met = Met { cells: Vec::with_capacity(BLOCK_AREA), places: [u16::MAX; BLOCK_AREA] };
    let own = find(plans, key);
    for f in own.iter().flat_map(|p| &p.flows) {
        let Some(cell) = met.cell(block, f.from) else { continue };
        cell.iter_mut().zip(f.ticks).for_each(|(n, t)| *n = n.saturating_sub(u64::from(t)));
    }
    for (n, (dx, dz)) in (0u8..).zip((-1..=1).flat_map(|dz| (-1..=1).map(move |dx| (dx, dz)))) {
        // Seen from the block they come from, this one lies the other way.
        let here = 8 - n;
        let Some(p) = find(plans, key.offset(dx, dz)).filter(|p| p.lands >> (9 * here) & 0x1ff != 0) else {
            continue;
        };
        for f in &p.flows {
            let lands = LANDS.get(f.from).and_then(|from| from.get(f.dir));
            if let Some((_, to)) = lands.filter(|(place, _)| *place == here) {
                let Some(cell) = met.cell(block, usize::from(*to)) else { continue };
                cell.iter_mut().zip(f.ticks).for_each(|(n, t)| *n += u64::from(t));
            }
        }
    }
    let mut spill = Ledger::new();
    let mut awake = 0;
    for (i, c) in met.cells {
        awake |= beside(i);
        let value = c.map(|n| u32::try_from(n).unwrap_or(u32::MAX));
        // Hardly ever is there more of a kind than a cell counts.
        if c.iter().fold(0, |all, n| all | n) > u64::from(u32::MAX) {
            for ((v, n), k) in value.iter().zip(c).zip(SoilKind::ALL) {
                let _ = spill.add(k, n.saturating_sub(u64::from(*v)));
            }
        }
        block.set_cell(i, value);
    }
    if let Some(p) = own {
        block.set_flowing(p.moving);
    }
    (spill, if block.flowing() == [0; 4] { awake } else { awake | OWN })
}

/// The cells of a block that soil leaves or comes to, as they are first met; the rest stay as they are.
struct Met {
    /// Which cell, and its ticks by kind.
    cells: Vec<(usize, [u64; 8])>,
    /// Where each cell of the block is among them; the last number of all where it is not.
    places: [u16; BLOCK_AREA],
}

impl Met {
    /// The ticks of `block`'s cell `i`, what it held when first asked for.
    #[inline]
    fn cell(&mut self, block: &LooseBlock, i: usize) -> Option<&mut [u64; 8]> {
        let place = self.places.get_mut(i)?;
        if *place == u16::MAX {
            *place = u16::try_from(self.cells.len()).unwrap_or(u16::MAX);
            self.cells.push((i, block.cell(i).map(u64::from)));
        }
        self.cells.get_mut(usize::from(*place)).map(|(_, cell)| cell)
    }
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

/// The plan for `key`, if it was awake.
fn find(plans: &[Plan], key: BlockKey) -> Option<&Plan> {
    plans.binary_search_by(|p| p.key.cmp(&key)).ok().and_then(|i| plans.get(i))
}

/// A cell's column or row in its block, `0..16`.
fn local(i: usize) -> i64 {
    i64::try_from(i).unwrap_or(0).rem_euclid(BLOCK_CELLS)
}
