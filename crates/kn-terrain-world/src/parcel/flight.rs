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

/// How steep landed soil may stand to a cell beside it: 35°, dry soil's repose, from which each kind slides on to its own.
const MOUND: f64 = 0.7;
/// How high on its cell a clod of a larger load is, a share of the cell's width.
const CLOD: f64 = 0.25;
/// The cells round one, and the most of them a clod rolls over.
const ROUND: [(i64, i64); 8] = [(1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, 1), (-1, -1), (1, -1)];
const ROLLS: usize = 64;

impl World {
    /// Lands `ticks` of `kind` on `cell`, clod by clod: each lies where it fell unless it would stand on loose soil too steep over a cell beside
    /// it, and then rolls down that heap to where it lies. On the one cell 800 kg of clay would stand 30 m high until it had slid down.
    fn mound(&mut self, cell: CellPos, kind: SoilKind, ticks: u32) {
        let mut held = [0; SoilKind::ALL.len()];
        if let Some(slot) = held.get_mut(kind.index()) {
            *slot = ticks;
        }
        let high = loose_units(held) * UNIT.value();
        let clods = floor_u64(high / (CLOD * CELL.value())).and_then(|n| u32::try_from(n).ok()).unwrap_or(0) + 1;
        let (each, more) = (ticks / clods, ticks % clods);
        let rise = high / f64::from(clods);
        for (k, from) in (0..clods).zip((0..ROUND.len()).cycle()) {
            let at = self.come_to_rest(cell, rise, from);
            self.deposit_wide(at, kind, u64::from(each + u32::from(k < more)));
        }
    }

    /// Where a clod `rise` high that falls on `cell` comes to lie, looking for the steepest way down `from` one of the cells round it on, by
    /// turns, so that a heap grows evenly to every side.
    fn come_to_rest(&self, cell: CellPos, rise: f64, from: usize) -> CellPos {
        let mut at = cell;
        for _ in 0..ROLLS {
            // What lies thin on a ledge stays there: only a heap sheds.
            if loose_units(self.loose_ticks(at)) * UNIT.value() + rise <= CLOD * CELL.value() {
                break;
            }
            // From its middle, so that the heap stands at the angle on the whole.
            let top = self.surface(at) + 0.5 * rise;
            let mut steepest = (MOUND, None);
            for (dx, dz) in ROUND.into_iter().cycle().skip(from).take(ROUND.len()) {
                let beside = CellPos::new(at.x + dx, at.z + dz);
                let away = if dx != 0 && dz != 0 { core::f64::consts::SQRT_2 } else { 1.0 } * CELL.value();
                let slope = (top - self.surface(beside)) / away;
                if slope > steepest.0 {
                    steepest = (slope, Some(beside));
                }
            }
            let Some(next) = steepest.1 else { break };
            at = next;
        }
        at
    }

    /// The surface at `cell`, solid and loose, in metres.
    #[must_use]
    pub fn surface(&self, cell: CellPos) -> f64 {
        let solid = i32::try_from(self.solid_units(cell)).map_or(0.0, f64::from);
        (solid + loose_units(self.loose_ticks(cell))) * UNIT.value()
    }
}
