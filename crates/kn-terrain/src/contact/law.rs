//! The law a cell's memory of pressure is written and read through (`docs/decisions.md` §161).

use kn_terrain_soil::{Bekker, SoilKind, wetted};
use kn_terrain_world::{CellPos, World};
use kn_units::{Meters, Pascals};

use super::rut::rut_height;

/// The sinkage law of the bank soil at `cell` with its solid surface at `solid` (40 µm units): its fill's kind
/// there or its strata's under the cell's original surface (`World::kind_at`; the top kind at or over the ground), wetted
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
    let kind = world
        .kind_at(cell, solid)
        .or_else(|| world.strata(cell).and_then(|s| s.layers().last().map(|l| l.0)))
        .unwrap_or(SoilKind::Loam);
    wetted(kind, f64::from(world.moisture(cell)) / 255.0)
}

/// A layer of the bank a contact has come down through: its law, and the depths under the contact's datum at which
/// what it meets of the layer starts and ends, metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossed {
    /// The layer's sinkage law.
    pub law: Bekker,
    /// Where it starts under the datum: 0 for the layer the datum lies in.
    pub top: f64,
    /// Where it ends under the datum, or the contact's floor where the floor lies in it.
    pub bottom: f64,
}

/// The layers of `cell`'s bank between a contact's virgin `datum` and its `floor` (heights, metres), from the top:
/// each with its own law, wetted to the cell's moisture as [`bank_law`]'s: the soil laid on the cell (`World::fill`),
/// then its strata under it. The first layer reaches up without end and the last down without end; the last layer
/// given is the one the floor lies in, with nothing met of it where the floor lies at the datum.
///
/// Soil laid in layers yields layer by layer: what a contact meets of a layer it meets from that layer's own top, not
/// from the ground's (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4: a plate pressed through a snow cover
/// presses the ground under it from there). Read through the lower soil's law as if that soil reached up to the
/// surface, 15 cm of snow over loam held a light truck's wheel back as a wall of loam 20 cm high
/// (`docs/decisions.md` §518).
pub fn crossed(world: &World, cell: CellPos, datum: f64, floor: f64) -> impl Iterator<Item = Crossed> + '_ {
    let wet = f64::from(world.moisture(cell)) / 255.0;
    let floor = floor.min(datum);
    // The soil laid on the native bank first, from its top; then what the native bank has left under it.
    let laid = world.fill(cell);
    let native = world.solid_units(cell) - world.fill_units(cell);
    let fill = laid.iter().rev().scan(world.solid_units(cell), |top, l| {
        *top -= i64::from(l.units);
        Some((l.kind, *top))
    });
    let strata = world.strata(cell).map_or(&[][..], |s| s.layers());
    let bank = strata.iter().scan(world.original_units(cell), |top, &(kind, thick)| {
        *top -= thick;
        Some((kind, *top))
    });
    let bank = bank.filter(move |&(_, bottom)| laid.is_empty() || bottom < native);
    let count = laid.len() + bank.clone().count();
    let bare = (count == 0).then_some(Crossed { law: wetted(SoilKind::Loam, wet), top: 0.0, bottom: datum - floor });
    let layers = fill.chain(bank).enumerate().scan(f64::INFINITY, move |top, (i, (kind, bottom))| {
        let bottom = if i + 1 == count { f64::NEG_INFINITY } else { rut_height(bottom).value() };
        Some((kind, std::mem::replace(top, bottom), bottom))
    });
    // The layer whose own span holds the floor is the last met; those wholly over the datum or under the floor are not
    // met.
    let met = layers.filter(move |&(_, top, bottom)| bottom < datum && floor < top).map(move |(kind, top, bottom)| {
        Crossed { law: wetted(kind, wet), top: (datum - top).max(0.0), bottom: datum - floor.max(bottom) }
    });
    bare.into_iter().chain(met)
}

/// The virgin pressure a flat contact of `width` meets at `floor` under its `datum` in `cell`'s bank (heights,
/// metres): Bekker's at its depth in the layer its floor lies in, no less than what it took to press through each
/// layer over it, whose pressed soil goes down with it (Meyerhof and Hanna, "Ultimate bearing capacity of foundations
/// on layered soils under inclined load", *Can. Geotech. J.* 15, 1978: the punched block carries the footing's load
/// down onto the layer below).
#[must_use]
pub fn virgin_pressure(world: &World, cell: CellPos, (datum, floor): (f64, f64), width: Meters) -> Pascals {
    let most = crossed(world, cell, datum, floor)
        .map(|c| c.law.pressure(width, Meters::new(c.bottom - c.top)).value())
        .fold(0.0, f64::max);
    Pascals::new(most)
}

/// The height to which `pressure` presses a flat contact of `width` down from `datum` in `cell`'s bank (heights,
/// metres): down Bekker's virgin curve of each layer in turn, on into the next where it presses through one.
#[must_use]
pub fn yields_to(world: &World, cell: CellPos, datum: f64, width: Meters, pressure: Pascals) -> f64 {
    let mut low = datum;
    for c in crossed(world, cell, datum, f64::NEG_INFINITY) {
        low = datum - c.top - c.law.sinkage(width, pressure).value();
        if low > datum - c.bottom {
            break;
        }
        low = datum - c.bottom;
    }
    low
}
