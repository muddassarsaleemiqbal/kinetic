//! The law a cell's memory of pressure is written and read through (`docs/decisions.md` §161).

use kn_terrain_soil::{Bekker, SoilKind, wetted};
use kn_terrain_world::{CellPos, World};

/// The sinkage law of the bank soil at `cell` with its solid surface at `solid` (40 µm units): the kind its strata
/// hold at that depth under the cell's original surface (the top kind where the bank stands at or above it), wetted
/// to the cell's moisture (`kn_terrain_soil::wetted`). Loose soil over the bank does not count: the memory is the
/// bank's.
///
/// A cell's memory is a pressure, and the depth it was pressed by is Bekker's sinkage under that pressure,
/// `z = (p / k)^(1 / n)` (Bekker 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.2). The pressure and the
/// depth stand for each other only through the law of the soil that carried it, so a contact writes it through this
/// law at the floor it pressed to and reads it back through this law at the cell's bank: the same law, since nothing
/// but a deeper press, which writes it again, moves the bank down. Read through another soil's law it means another
/// depth, and with Wong's small exponents a very different one (Table 2.3: a wet heavy clay's 91 kPa at 0.2 m, read
/// through a wet sandy loam's `n = 0.2`, is 17 m).
#[must_use]
pub fn bank_law(world: &World, cell: CellPos, solid: i64) -> Bekker {
    let depth = (world.original_units(cell) - solid).max(0);
    let kind = world
        .strata(cell)
        .and_then(|s| s.kind_at(depth).or_else(|| s.layers().last().map(|l| l.0)))
        .unwrap_or(SoilKind::Loam);
    wetted(kind, f64::from(world.moisture(cell)) / 255.0)
}
