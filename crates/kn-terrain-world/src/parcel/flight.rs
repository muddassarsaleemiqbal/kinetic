//! A parcel's flight and landing.

use kn_terrain_soil::SoilKind;
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::cave::GRAVITY;
use crate::coord::{CELL, CellPos, UNIT};
use crate::relax::{floor_u64, loose_units};
use crate::world::World;

/// A parcel's number: parcels advance and land in this order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct ParcelId(pub u64);

/// Soil in the air.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Parcel {
    /// Its number.
    pub id: ParcelId,
    /// Its soil.
    pub kind: SoilKind,
    /// Its ticks.
    pub ticks: u32,
    /// Where it is: east, up, south, in metres.
    pub position: [Meters; 3],
    /// How fast it moves: east, up, south.
    pub velocity: [MetersPerSecond; 3],
}

impl World {
    /// Launches `ticks` of `kind` from `position` at `velocity` and returns its number.
    pub fn launch(
        &mut self,
        kind: SoilKind,
        ticks: u32,
        position: [Meters; 3],
        velocity: [MetersPerSecond; 3],
    ) -> ParcelId {
        let id = ParcelId(self.next_parcel);
        self.next_parcel = self.next_parcel.wrapping_add(1);
        // Numbers only grow, so pushing keeps the list in order.
        self.parcels.push(Parcel { id, kind, ticks, position, velocity });
        id
    }

    /// The parcels in the air, in number order.
    #[must_use]
    pub fn parcels(&self) -> &[Parcel] {
        &self.parcels
    }
}

/// Advances every parcel by `dt` under gravity alone (semi-implicit Euler: the velocity first, then the position
/// with the new velocity) and lands, in number order, each one that has reached the surface; returns how many
/// landed. Air drag is left out: a soil clod's drag over a pour of a few metres changes its landing by less than a
/// cell.
pub fn advance_parcels(world: &mut World, dt: Seconds) -> usize {
    let h = dt.value();
    let mut landed: Vec<(CellPos, SoilKind, u32)> = Vec::new();
    let mut flying = Vec::with_capacity(world.parcels.len());
    for mut p in core::mem::take(&mut world.parcels) {
        let [vx, vy, vz] = p.velocity.map(MetersPerSecond::value);
        let vy = vy - GRAVITY * h;
        let [x, y, z] = p.position.map(Meters::value);
        let (x, y, z) = (x + vx * h, y + vy * h, z + vz * h);
        p.velocity = [vx, vy, vz].map(MetersPerSecond::new);
        p.position = [x, y, z].map(Meters::new);
        let cell = cell_at(x, z);
        let surface = world.surface(cell);
        if y <= surface {
            landed.push((cell, p.kind, p.ticks));
        } else {
            flying.push(p);
        }
    }
    world.parcels = flying;
    let count = landed.len();
    for (cell, kind, ticks) in landed {
        world.deposit_wide(cell, kind, u64::from(ticks));
    }
    count
}

/// The cell under `x`, `z` metres.
fn cell_at(x: f64, z: f64) -> CellPos {
    let c = |m: f64| {
        let f = libm::floor(m / CELL.value());
        // Cells past ±2⁶³ do not exist; a parcel that far away lands at the edge.
        if f >= 0.0 {
            floor_u64(f).and_then(|n| i64::try_from(n).ok()).unwrap_or(i64::MAX)
        } else {
            floor_u64(-f).and_then(|n| i64::try_from(n).ok()).map_or(i64::MIN, |n| -n)
        }
    };
    CellPos::new(c(x), c(z))
}

impl World {
    /// The surface at `cell`, solid and loose, in metres.
    #[must_use]
    pub fn surface(&self, cell: CellPos) -> f64 {
        let solid = i32::try_from(self.solid_units(cell)).map_or(0.0, f64::from);
        (solid + loose_units(self.loose_ticks(cell))) * UNIT.value()
    }
}
