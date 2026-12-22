//! One caving pass over the patches marked unstable: every crest planned from one snapshot in parallel, then
//! applied in patch order.
//!
//! Water weakens a face (`terrain.md` §3.6): one whose toe stands in open water, or whose crest or toe is soaked through,
//! has its soil's saturated strength, and its weight is the saturated soil's, but the buoyant soil's for the share of its
//! height that is under water. So a face stands while a flood holds it up and caves as it drains away.

use rayon::prelude::*;

use kn_terrain_soil::{SoilKind, buoyant_density, saturated_density, saturated_strength};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, PascalsPerMeter, Radians};

use crate::cave::face::{GRAVITY, stable_height};
use crate::cave::shore::{Shore, toe_height};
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

/// The height each kind's face holds over each run, in 40 µm units: `[kind][state][diagonal][cells − 1]`, its state the
/// ground as it lies, soaked through, and under water.
type Holds = [[[[f64; 8]; 2]; 3]; 8];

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
        world.set_bank(cave.cell, cave.bank);
        for (k, &n) in SoilKind::ALL.iter().zip(&cave.ticks) {
            caved = caved.saturating_add(n);
            world.deposit_wide(cave.cell, *k, n);
        }
    }
    caved
}

/// The height table for every kind and run.
fn holds() -> Holds {
    let mut out = [[[[0.0; 8]; 2]; 3]; 8];
    for (states, kind) in out.iter_mut().zip(SoilKind::ALL) {
        let p = kind.params();
        let (cohesion, friction) = saturated_strength(kind);
        let soils = [
            (p.cohesion, p.friction, p.bank_density),
            (cohesion, friction, saturated_density(kind)),
            (cohesion, friction, buoyant_density(kind)),
        ];
        for (row, soil) in states.iter_mut().zip(soils) {
            *row = held(soil);
        }
    }
    out
}

/// The heights a soil of a cohesion, a friction and a density holds.
fn held((cohesion, friction, density): (Pascals, Radians, KilogramsPerCubicMeter)) -> [[f64; 8]; 2] {
    let gamma = PascalsPerMeter::new(density.value() * GRAVITY);
    [1.0, libm::sqrt(2.0)].map(|step| {
        let mut runs = [0.0; 8];
        for (cells, h) in (1u32..).zip(runs.iter_mut()) {
            let run = Meters::new(f64::from(cells) * step * CELL.value());
            *h = stable_height(cohesion, friction, gamma, run).value() / UNIT.value();
        }
        runs
    })
}

/// The crests of patch `key` that fail.
fn plan_patch(world: &World, key: PatchKey, holds: &Holds) -> Vec<Cave> {
    let mut out = Vec::new();
    let o = key.origin();
    let shores = world.shores_near(key, 1.5);
    for z in 0..PATCH_CELLS {
        for x in 0..PATCH_CELLS {
            if let Some(c) = plan_cell(world, CellPos::new(o.x + x, o.z + z), holds, &shores) {
                out.push(c);
            }
        }
    }
    out
}

/// Whether the crest at `cell` fails, and by how much.
fn plan_cell(world: &World, cell: CellPos, holds: &Holds, shores: &[Shore]) -> Option<Cave> {
    let bank = world.solid_units(cell);
    let kind = world.kind_at(cell, bank)?;
    let [lying, soaked, under] = holds.get(kind.index())?;
    let top = exact(bank)?;
    let full = |cell: CellPos| world.moisture(cell) == u8::MAX;
    let crest = full(cell);
    let mut drop = 0.0f64;
    for d in &DIRS {
        let way = usize::from(d.diagonal);
        let mut toe = cell;
        for ((&dry, &wet), &below) in lying.get(way)?.iter().zip(soaked.get(way)?).zip(under.get(way)?) {
            toe = toe.step(*d);
            let surface = exact(world.solid_units(toe))? + loose_units(world.loose_ticks(toe));
            let surface = if shores.is_empty() { surface } else { toe_height(shores, cell, toe, surface) };
            let hold = if crest || full(toe) {
                let share = (world.flooded(toe) / UNIT.value() / (top - surface).max(1.0)).min(1.0);
                wet + (below - wet) * share
            } else {
                dry
            };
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
    let (units, ticks) = world.cut_ticks(cell, whole)?;
    Some(Cave { cell, bank: i32::try_from(bank - units).ok()?, ticks })
}

/// A height in units as a float (exact: heights are far below 2⁵³ units).
fn exact(units: i64) -> Option<f64> {
    i32::try_from(units).ok().map(f64::from)
}
