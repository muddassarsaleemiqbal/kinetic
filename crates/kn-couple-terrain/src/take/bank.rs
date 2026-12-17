//! Lowering the bank where a tool swept it, and counting what came out.
//!
//! A unit of bank is one 0.125 m cell 40 µm deep, 6.25 × 10⁻⁷ m³; at a whole bank density `ρ` kg/m³ it weighs exactly
//! `ρ` ticks of 625 µg (`terrain.md` §2.4), so the soil a cut takes is an integer the ledger keeps to the tick, by kind
//! from the cell's strata. Bedrock is not soil: a cut stops at it, and the rest of what the sweep asked for stays.

use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::CellIndex;
use kn_terrain_world::{CellPos, World};

/// What a cut took from the bank.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Taken {
    /// Each cell lowered and by how many units, in the order cut.
    pub cells: Vec<(CellPos, i64)>,
    /// The soil, by kind, in ticks.
    pub soil: Ledger,
}

/// Lowers the bank by each `(cell, units)` of a sweep, no deeper than bedrock, and returns the soil it took. A cell
/// whose count would not fit an integer is left as it is.
pub fn take(world: &mut World, cut: &[(CellIndex, i64)]) -> Taken {
    let mut out = Taken::default();
    for &(at, units) in cut {
        let cell = CellPos { x: at.x, z: at.z };
        let Some((lower, ticks)) = lowered(world, cell, units) else { continue };
        let mut soil = out.soil;
        if !SoilKind::ALL.iter().zip(ticks).all(|(&k, n)| soil.add(k, n)) {
            continue;
        }
        let bank = world.solid_units(cell) - lower;
        let Ok(bank) = i32::try_from(bank) else { continue };
        world.set_bank(cell, bank);
        out.soil = soil;
        out.cells.push((cell, lower));
    }
    out
}

/// How far `cell` can go down for `units` before bedrock, and the ticks of each kind that come out.
fn lowered(world: &World, cell: CellPos, units: i64) -> Option<(i64, [u64; 8])> {
    let strata = world.strata(cell)?;
    let depth = world.original_units(cell) - world.solid_units(cell);
    let lower = units.min(strata.soil_depth() - depth).max(0);
    if lower == 0 {
        return None;
    }
    Some((lower, strata.ticks(depth, lower)?))
}
