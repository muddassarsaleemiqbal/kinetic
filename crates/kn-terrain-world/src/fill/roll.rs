//! Loose soil a contact rolls or treads into ground (`terrain.md` §3.7): it stands under the contact as fill, and the
//! fill gets denser under it as far as the load and the soil's moisture allow ([`kn_terrain_soil::compacted`]).

use kn_terrain_soil::compacted;
use kn_units::{Meters, Pascals, Seconds};

use super::Layer;
use crate::coord::{CELL, CellPos, PatchKey, UNIT};
use crate::press::f64_of;
use crate::relax::{floor_u64, loose_units};
use crate::world::World;

/// How long a load takes to close all but `1/e` of what the soil under it has left to give. A pneumatic roller's tyre
/// 0.25 m long at 6 km/h stands 0.15 s on the soil, so that a pass closes a third and eight passes 95 %, as rolled
/// fill does (Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, §6.8: four to eight passes for most of
/// it, little more after ten). A choice of this design: no source gives it as a time.
const KNEADED: f64 = 0.4;

/// Slices of a layer over which its load is taken as one.
const SLICES: u32 = 4;

/// Loose soil no thicker than this share of a contact's breadth is squeezed out from under it, down to the ground that
/// carries the load: a load is still nine tenths of itself a quarter of its breadth down (Boussinesq's strip; Das 2010,
/// §10.7).
const THIN: f64 = 0.25;

/// A load on a cell's fill: its pressure on the ground, the two sides of what it is spread over, and the soil's moisture.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Rolled {
    pub pressure: Pascals,
    pub sides: [Meters; 2],
    pub saturation: f64,
}

impl Rolled {
    /// The pressure `depth` metres down under its middle, as an elastic half-space carries it (Boussinesq's, over a rectangle:
    /// Newmark 1935; Das 2010, §10.10), which every part of a lane has over it as the contact goes by. The 2:1 method's is the
    /// mean over a wider and wider square: under a drum, a strip as narrow as its touch, it is two thirds of this.
    fn at(&self, depth: f64) -> Pascals {
        let z = depth.max(0.0);
        let [a, b] = self.sides.map(|side| 0.5 * side.value().max(CELL.value()));
        if z <= 0.0 {
            return self.pressure;
        }
        let c = libm::sqrt(a * a + b * b + z * z);
        let share = libm::atan(a * b / (z * c)) + a * b * z / c * (1.0 / (a * a + z * z) + 1.0 / (b * b + z * z));
        Pascals::new(self.pressure.value() * share * core::f64::consts::FRAC_2_PI)
    }

    /// How thick `layer`, its top `depth` metres down, ends up under this load: no thicker than it is.
    pub fn leaves(&self, layer: &Layer, depth: f64) -> u32 {
        let slice = f64::from(layer.units) * UNIT.value() / f64::from(SLICES);
        let units: f64 = (0..SLICES)
            .map(|i| {
                let pressure = self.at(depth + (f64::from(i) + 0.5) * slice);
                f64::from(layer.ticks) / f64::from(SLICES) / compacted(layer.kind, self.saturation, pressure).value()
            })
            .sum();
        floor_u64(libm::ceil(units)).and_then(|n| u32::try_from(n).ok()).map_or(layer.units, |n| n.min(layer.units))
    }
}

impl World {
    /// The load `pressure` over a contact of `sides` on the fill at `cell`, at its moisture.
    pub(crate) fn rolled(&self, cell: CellPos, pressure: Pascals, sides: [Meters; 2]) -> Rolled {
        Rolled { pressure, sides, saturation: f64::from(self.moisture(cell)) / 255.0 }
    }

    /// Makes ground of the loose soil lying on `cell`, at its loose density, as a contact `breadth` broad comes onto it:
    /// it stands on that soil, not in it, and the ground forgets the pressure it carried, which this soil has not.
    ///
    /// Two kinds of loose soil stay as they are, to be pushed aside: a cover too thin beside the contact to carry it,
    /// and what has slid back into a rut in the native bank (ground that remembers a load, under where it once lay),
    /// with no more over the rut's brim than such a cover: a wheel lifted on its own rut's slump would press it out and
    /// be lifted again.
    pub fn tread_in(&mut self, cell: CellPos, breadth: Meters) {
        let solid = f64_of(self.solid_units(cell));
        let top = solid + loose_units(self.loose_ticks(cell));
        let rut = self.fill(cell).is_empty() && self.preconsolidation(cell).value() > 0.0;
        let from = if rut { solid.max(f64_of(self.original_units(cell))) } else { solid };
        if (top - from) * UNIT.value() <= THIN * breadth.value() {
            return;
        }
        self.till(cell);
    }

    /// Kneads the fill at `cell` for `time` under `pressure` over a contact of `sides`: each layer goes a share of the way to the
    /// density that load leaves it at, at its depth and moisture, keeping every tick in the cell, and the ground goes
    /// down with it. Soil too wet to be pressed closer, and soil as dense already, gives nothing.
    pub fn knead(&mut self, cell: CellPos, (pressure, sides): (Pascals, [Meters; 2]), time: Seconds) {
        if self.fill(cell).is_empty() {
            return;
        }
        let load = self.rolled(cell, pressure, sides);
        let part = 1.0 - libm::exp(-time.value().max(0.0) / KNEADED);
        let mut layers = self.fill(cell).to_vec();
        let (mut depth, mut gave) = (0.0, 0i64);
        for layer in layers.iter_mut().rev() {
            let room = layer.units - load.leaves(layer, depth);
            depth += f64::from(layer.units) * UNIT.value();
            // A whole unit at least, so that the last of it is not left for ever.
            let give = floor_u64(libm::ceil(f64::from(room) * part)).and_then(|n| u32::try_from(n).ok()).unwrap_or(0);
            let give = give.min(room);
            layer.units -= give;
            gave += i64::from(give);
        }
        // Lifts of one soil rolled on one another are one layer.
        layers.dedup_by(|over, under| {
            let same = over.kind == under.kind && !over.is_tilled() && !under.is_tilled();
            let sum = under.ticks.checked_add(over.ticks).zip(under.units.checked_add(over.units));
            let Some((ticks, units)) = sum.filter(|_| same) else { return false };
            (under.ticks, under.units) = (ticks, units);
            true
        });
        if layers.as_slice() == self.fill(cell) {
            return;
        }
        let Ok(top) = i32::try_from(self.solid_units(cell) - gave) else { return };
        self.set_fill(cell, layers);
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
            p.set_bank(cell, top);
        }
        if gave > 0 {
            self.shaken(cell);
        }
    }
}
