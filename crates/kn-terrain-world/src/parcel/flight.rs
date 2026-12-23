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

    /// Takes the parcel numbered `id` out of the air; none where it has landed or was never thrown.
    pub fn catch_parcel(&mut self, id: ParcelId) -> Option<Parcel> {
        let at = self.parcels.binary_search_by_key(&id, |p| p.id).ok()?;
        Some(self.parcels.remove(at))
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
        let cell = CellPos::under(Meters::new(x), Meters::new(z));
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
        world.mound(cell, kind, ticks);
    }
    count
}

/// How steep the mound is that more than a clod lands as: 35°, dry soil's repose, from which each kind slides on to its own.
const MOUND: f64 = 0.7;

impl World {
    /// Lands `ticks` of `kind` on `cell`: a clod no higher than the cell is wide on it alone, and a load as the mound it falls into, a cone about the
    /// cell. On the one cell 800 kg of clay would stand 30 m high until it had slid down. No soil lands on what stands over the mound's own reach.
    fn mound(&mut self, cell: CellPos, kind: SoilKind, ticks: u32) {
        let mut held = [0; SoilKind::ALL.len()];
        if let Some(slot) = held.get_mut(kind.index()) {
            *slot = ticks;
        }
        let (side, high) = (CELL.value(), loose_units(held) * UNIT.value());
        if high <= side {
            return self.deposit_wide(cell, kind, u64::from(ticks));
        }
        let reach = libm::cbrt(3.0 * high * side * side / (core::f64::consts::PI * MOUND));
        let ground = self.surface(cell);
        let across = floor_u64(reach / side).and_then(|n| i32::try_from(n).ok()).unwrap_or(0);
        let mut places = Vec::new();
        for dz in -across..=across {
            for dx in -across..=across {
                let at = CellPos::new(cell.x + i64::from(dx), cell.z + i64::from(dz));
                let share = reach - libm::hypot(f64::from(dx), f64::from(dz)) * side;
                if share > 0.0 && self.surface(at) <= ground + reach {
                    places.push((at, share));
                }
            }
        }
        let whole: f64 = places.iter().map(|(_, share)| share).sum();
        let mut left = u64::from(ticks);
        for (at, share) in places {
            let n = floor_u64(f64::from(ticks) * share / whole).unwrap_or(0).min(left);
            left -= n;
            self.deposit_wide(at, kind, n);
        }
        self.deposit_wide(cell, kind, left);
    }

    /// The surface at `cell`, solid and loose, in metres.
    #[must_use]
    pub fn surface(&self, cell: CellPos) -> f64 {
        let solid = i32::try_from(self.solid_units(cell)).map_or(0.0, f64::from);
        (solid + loose_units(self.loose_ticks(cell))) * UNIT.value()
    }
}
