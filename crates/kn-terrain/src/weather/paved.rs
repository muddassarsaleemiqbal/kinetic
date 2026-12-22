//! Rain in the ruts of a paved road (`weather-precip.md` §2.1, §9): the film a road sheds down its fall is the patch's
//! (`kn_terrain_world::RoadFilm`); what gathers where wheels have worn it down stands on the cell, as a puddle does on soil.
//!
//! A cell lies in a rut by as much as the ground within a metre of it on both sides, along x or along z, stands over it.
//! What the road beside it sheds runs into it, and stands until it dries where the rut is closed at its ends or as good as
//! level; down a fall it runs off along the rut, as deep as Manning's law has its sheet run.

use kn_math::det;
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, PatchKey, UNIT, World};
use kn_units::{MetersPerSecond, Seconds};

use super::ground::Falls;

/// How far to each side a rut's shoulder is looked for, cells: a metre.
const REACH: i64 = 8;
/// How much more than falls on it runs into a rut: the lane's two metres beside it into its 0.7.
const GATHERS: u32 = 3;
/// The road whose rain a rut carries off at a point, m²/m: two metres of lane, ten metres up it.
const SHEDS: f64 = 2.0 * 10.0 / 0.7;
/// Asphalt's roughness, s/m^(1/3) (Chow, *Open-Channel Hydraulics*, 1959, Table 5-6), and the fall under which a road counts
/// as level (`weather-precip.md` §9).
const ROUGH: f64 = 0.015;
const LEVEL: f64 = 1e-3;
/// How long a rut takes to run down to what the rain keeps in it, s (`weather-precip.md` §2.1: 45 to 180).
const RUNS: f64 = 60.0;

/// The heights of a patch's ground and of a metre round it, in 40 µm units, row by row: what its ruts are found in, all at once.
pub(super) struct Lay {
    corner: CellPos,
    heights: Vec<i64>,
}

/// The side of a [`Lay`], cells.
const SIDE: i64 = PATCH_CELLS + 2 * REACH;

impl Lay {
    /// The ground of the patch `key`.
    pub(super) fn of(world: &World, key: PatchKey) -> Self {
        let o = key.origin();
        let corner = CellPos::new(o.x - REACH, o.z - REACH);
        let mut heights = Vec::with_capacity(4096);
        for z in 0..SIDE {
            for x in 0..SIDE {
                let cell = CellPos::new(corner.x + x, corner.z + z);
                heights.push(world.solid_units(cell));
            }
        }
        Self { corner, heights }
    }

    /// How far the ground `n` cells along `(dx, dz)` from `cell` stands over it.
    fn over(&self, cell: CellPos, (dx, dz): (i64, i64), n: i64) -> i64 {
        let at = |x: i64, z: i64| {
            let i = usize::try_from((z - self.corner.z) * SIDE + x - self.corner.x).ok()?;
            self.heights.get(i).copied()
        };
        let there = at(cell.x + n * dx, cell.z + n * dz).unwrap_or(0);
        there - at(cell.x, cell.z).unwrap_or(there)
    }
}

/// The water standing on the bare rock or paving of `cell` in `lay`, `was` nm, after `falls`.
pub(super) fn standing(lay: &Lay, cell: CellPos, was: u32, falls: &Falls) -> u32 {
    let dried = |nm: u32| nm.saturating_sub(falls.evaporation);
    let Some(rut) = Rut::at(lay, cell) else { return dried(was) };
    let deep = nanometres(rut.deep);
    if was > deep {
        // Open water, or what runs over the ground from elsewhere.
        return dried(was);
    }
    let rain = f64::from(falls.rain) * 1e-9 / falls.dt.value().max(1e-9);
    let holds = nanometres(rut.holds(rain)).min(deep);
    if was > holds {
        let runs = f64::from(was - holds) * 1e-9 * (falls.dt.value() / RUNS).min(1.0);
        return dried(was - nanometres(runs).min(was - holds));
    }
    dried(was.saturating_add(falls.rain.saturating_mul(GATHERS)).min(holds))
}

/// Where a cell lies in worn paving.
struct Rut {
    /// How far under its lower shoulder, m, and under what closes its ends within a metre.
    deep: f64,
    closed: f64,
    /// How it falls along itself, m/m.
    falls: f64,
}

impl Rut {
    /// `cell`'s, if both its sides stand over it along x or along z.
    fn at(lay: &Lay, cell: CellPos) -> Option<Self> {
        let over = |way: (i64, i64)| (1..=REACH).map(|n| lay.over(cell, way, n)).max().unwrap_or(0).max(0);
        let (x, z) = (over((1, 0)).min(over((-1, 0))), over((0, 1)).min(over((0, -1))));
        let (deep, closed) = (x.max(z), x.min(z));
        if deep == 0 {
            return None;
        }
        // Along the rut: across its shallower way.
        let ends = if x >= z { [(0, 1), (0, -1)] } else { [(1, 0), (-1, 0)] };
        let drop = ends.map(|way| lay.over(cell, way, REACH)).into_iter().min().unwrap_or(0).min(0);
        Some(Self { deep: metres(deep), closed: metres(closed), falls: metres(-drop) / metres_of(REACH) })
    }

    /// How deep water stands or runs in it under `rain`, m/s.
    fn holds(&self, rain: f64) -> f64 {
        if self.falls < LEVEL {
            return self.deep;
        }
        let runs = det::pow(ROUGH * rain * SHEDS / det::sqrt(self.falls), 0.6);
        self.closed.max(runs)
    }
}

/// `units` of 40 µm, in metres.
fn metres(units: i64) -> f64 {
    f64::from(i32::try_from(units).unwrap_or(i32::MAX)) * UNIT.value()
}

/// The length of `cells`, m.
fn metres_of(cells: i64) -> f64 {
    f64::from(i32::try_from(cells).unwrap_or(i32::MAX)) * CELL.value()
}

/// A depth in metres as whole nanometres.
fn nanometres(depth: f64) -> u32 {
    super::nanometres(MetersPerSecond::new(depth), Seconds::new(1.0))
}

#[cfg(test)]
mod tests;
