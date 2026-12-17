//! One caving pass over the patches marked unstable: every crest planned from one snapshot in parallel, then
//! applied in patch order.

use rayon::prelude::*;

use kn_terrain_soil::SoilKind;
use kn_units::{Meters, PascalsPerMeter};

use crate::cave::face::{GRAVITY, stable_height};
use crate::coord::{CELL, CellPos, DIRS, PATCH_CELLS, PatchKey, UNIT};
use crate::relax::{SETTLE, floor_u64, loose_units};
use crate::world::World;

/// How far a crest looks for its toe: eight cells, 1 m (`terrain.md` §4.3, `MARCH`).
pub const MARCH: i64 = 8;

/// A crest that fails: its new bank and the loose ticks its failed bank makes.
struct Cave {
    cell: CellPos,
    bank: i32,
    ticks: [u64; 8],
}

/// The height each kind's face holds over each run, in 40 µm units: `[kind][diagonal][cells − 1]`.
type Holds = [[[f64; 8]; 2]; 8];

/// Checks every crest in the unstable patches, drops the ones that fail, and returns the ticks of bank they turned
/// into loose soil.
pub fn cave_pass(world: &mut World) -> u64 {
    let unstable = core::mem::take(&mut world.unstable);
    if unstable.is_empty() {
        return 0;
    }
    let holds = holds();
    let plans: Vec<Vec<Cave>> = {
        let w: &World = world;
        unstable.par_iter().map(|&k| plan_patch(w, k, &holds)).collect()
    };
    let mut caved = 0u64;
    for cave in plans.iter().flatten() {
        if let Some(p) = world.patches.get_mut(PatchKey::of(cave.cell)) {
            p.set_bank(cave.cell, cave.bank);
        }
        for (k, &n) in SoilKind::ALL.iter().zip(&cave.ticks) {
            caved = caved.saturating_add(n);
            world.deposit_wide(cave.cell, *k, n);
        }
        world.shaken(cave.cell);
    }
    caved
}

/// The height table for every kind and run.
fn holds() -> Holds {
    let mut out = [[[0.0; 8]; 2]; 8];
    for (row, kind) in out.iter_mut().zip(SoilKind::ALL) {
        let p = kind.params();
        let gamma = PascalsPerMeter::new(p.bank_density.value() * GRAVITY);
        for (diagonal, runs) in row.iter_mut().enumerate() {
            let step = if diagonal == 1 { libm::sqrt(2.0) } else { 1.0 };
            for (cells, h) in (1u32..).zip(runs.iter_mut()) {
                let run = Meters::new(f64::from(cells) * step * CELL.value());
                *h = stable_height(p.cohesion, p.friction, gamma, run).value() / UNIT.value();
            }
        }
    }
    out
}

/// The crests of patch `key` that fail.
fn plan_patch(world: &World, key: PatchKey, holds: &Holds) -> Vec<Cave> {
    let mut out = Vec::new();
    let o = key.origin();
    for z in 0..PATCH_CELLS {
        for x in 0..PATCH_CELLS {
            if let Some(c) = plan_cell(world, CellPos::new(o.x + x, o.z + z), holds) {
                out.push(c);
            }
        }
    }
    out
}

/// Whether the crest at `cell` fails, and by how much.
fn plan_cell(world: &World, cell: CellPos, holds: &Holds) -> Option<Cave> {
    let bank = world.solid_units(cell);
    let original = world.original_units(cell);
    let strata = world.strata(cell)?;
    let depth = original - bank;
    let kind = strata.kind_at(depth.max(0))?;
    let table = holds.get(kind.index())?;
    let top = exact(bank)?;
    let mut drop = 0.0f64;
    for d in &DIRS {
        let runs = table.get(usize::from(d.diagonal))?;
        let mut toe = cell;
        for &hold in runs {
            toe = toe.step(*d);
            let surface = exact(world.solid_units(toe))? + loose_units(world.loose_ticks(toe));
            let need = top - surface - hold;
            if need > SETTLE {
                drop = drop.max(need);
            }
        }
    }
    if drop <= 0.0 {
        return None;
    }
    // Whole units, rounded up so the crest ends at or below the height it holds, and never into bedrock.
    let whole = i64::try_from(floor_u64(drop)?).ok()? + 1;
    let units = whole.min(bank - (original - strata.soil_depth()));
    if units <= 0 {
        return None;
    }
    let per_kind = strata.split(depth, units);
    let mut ticks = [0u64; 8];
    for ((t, &n), k) in ticks.iter_mut().zip(&per_kind).zip(SoilKind::ALL) {
        // One unit of bank at a whole density ρ kg/m³ weighs exactly ρ ticks (`terrain.md` §2.4).
        let rho = floor_u64(k.params().bank_density.value())?;
        *t = u64::try_from(n).ok()?.checked_mul(rho)?;
    }
    Some(Cave { cell, bank: i32::try_from(bank - units).ok()?, ticks })
}

/// A height in units as a float (exact: heights are far below 2⁵³ units).
fn exact(units: i64) -> Option<f64> {
    i32::try_from(units).ok().map(f64::from)
}
