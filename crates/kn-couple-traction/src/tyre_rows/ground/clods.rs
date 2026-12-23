//! The mud a tyre carries out of a field and leaves on a road (`tyres.md` §5.2 item 2): clay that packs the grooves between its lugs
//! ([`kn_tyre::soft::Mud`]) is taken off the ground it rolls on and laid down loose where it leaves them, on whatever the tyre then stands
//! on, to the last unit. On hard ground it is a film that takes grip from every tyre after it ([`kn_tyre::road::mud_grip`]).
//!
//! A tyre does this only where somebody keeps its clods: they carry soil that the terrain has to give back to them each step.

use core::f64::consts::TAU;

use kn_physics::World;
use kn_terrain::{Commit, Edit};
use kn_terrain_contact::{PatchQuery, PatchSample};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Kilograms, Meters};

use super::press::GroundTyre;

/// The share of a tread that is groove: a bar lug's (its lugs take a quarter to a third of it).
const OPEN: f64 = 0.7;
/// How much less or more than its grooves hold it carries before it takes some or leaves some, of what they hold.
const FINE: f64 = 0.000_4;
/// How full of water mud is that has dried, and that sticks to a tyre, of its pores; and the water on it that makes it as slick, m (the first and
/// the last are estimates).
const DRIES: f64 = 0.35;
const STICKS: f64 = 0.65;
const WETS: f64 = 0.000_1;

/// The mud on one tyre.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clods {
    id: u32,
    soil: Ledger,
    /// What is on its way to it from the ground, kg.
    asked: f64,
}

impl Clods {
    /// None yet, on a tyre whose mud goes by the number `id` in the terrain's commits: one of its own, not the tyre's.
    #[must_use]
    pub fn new(id: u32) -> Self {
        Self { id, ..Self::default() }
    }

    /// The mud it carries.
    #[must_use]
    pub const fn carried(&self) -> Ledger {
        self.soil
    }

    /// Takes in the soil the terrain cut for its number.
    pub fn fill(&mut self, id: u32, soil: &mut Ledger) -> bool {
        if id != self.id {
            return false;
        }
        self.asked = 0.0;
        self.soil.absorb(soil)
    }

    /// What `tyre`'s grooves hold when full.
    #[must_use]
    pub fn most(tyre: &GroundTyre) -> Kilograms {
        let size = tyre.tyre().size();
        let volume = TAU * size.free.value() * size.tread.value() * OPEN * size.lugs.value();
        Kilograms::new(volume * SoilKind::Clay.params().bank_density.value())
    }

    /// Its weight on `tyre`'s wheel over the coming step.
    pub fn weigh(&self, world: &mut World, tyre: &GroundTyre) {
        let wheel = tyre.tyre().wheel();
        if let Some(at) = world.pose(wheel).map(|p| p.position) {
            let down = world.settings().gravity * self.soil.mass().value();
            world.apply_force(wheel, down, at);
        }
    }

    /// What `tyre` takes off `ground` where it stands, or leaves there, as its grooves have filled or cleared.
    pub fn commits(&mut self, tyre: &GroundTyre, ground: &Ground) -> Vec<Commit> {
        let Some(query) = tyre.found.as_ref().map(|f| f.query) else { return Vec::new() };
        let most = Self::most(tyre).value();
        let has = self.soil.mass().value();
        let short = tyre.tyre().mud().packed() * most - has - self.asked;
        let edits = if short > FINE * most {
            self.takes(ground, &query, short)
        } else if short < -FINE * most && has > 0.0 {
            self.leaves(&query, -short / has)
        } else {
            return Vec::new();
        };
        (0..).zip(edits).map(|(sub, edit)| Commit { body: self.id, sub, edit }).collect()
    }

    /// Cuts `mass` of clay off the cells under it, evenly.
    fn takes(&mut self, ground: &Ground, query: &PatchQuery, mass: f64) -> Vec<Edit> {
        let clay = |cell: &CellPos| ground.kind_at(*cell, ground.solid_units(*cell)) == Some(SoilKind::Clay);
        let cells: Vec<CellPos> = across(query).filter(clay).collect();
        let each = CELL.value() * CELL.value() * UNIT.value() * SoilKind::Clay.params().bank_density.value();
        let layer = each * cells.iter().fold(0.0, |n, _| n + 1.0);
        if layer <= 0.0 || mass < layer {
            return Vec::new();
        }
        let units = i64::from(whole(mass / layer));
        self.asked += layer * f64::from(whole(mass / layer));
        cells.into_iter().map(|cell| Edit::Cut { cell, units }).collect()
    }

    /// Lays `part` of what it carries on the cells under it, evenly.
    fn leaves(&mut self, query: &PatchQuery, part: f64) -> Vec<Edit> {
        let cells: Vec<CellPos> = across(query).collect();
        let count = u64::try_from(cells.len()).unwrap_or(0);
        let some = share(self.soil.total(), part);
        let each = some.checked_div(count).unwrap_or(0);
        let mut out = Vec::new();
        for cell in cells {
            let some = self.soil.take(each);
            for kind in SoilKind::ALL {
                if let Ok(ticks) = u32::try_from(some.ticks(kind))
                    && ticks > 0
                {
                    out.push(Edit::Deposit { cell, kind, ticks });
                }
            }
        }
        out
    }
}

/// How deep the mud lies on hard ground under a patch that `found` answered `query` for, on the mean, and how wet it is: 1 with water on it
/// or as full of it as a field's that sticks to tyres.
pub(super) fn filmed(ground: &Ground, query: &PatchQuery, found: &PatchSample) -> (Meters, f64) {
    let points = || found.point_loose.iter().take(usize::from(query.sample_count));
    let count = points().fold(0.0, |n, _| n + 1.0_f64).max(1.0);
    let mud = points().map(|d| d.value()).sum::<f64>() / count;
    if mud <= 0.0 {
        return (Meters::new(0.0), 0.0);
    }
    let [x, _, z] = query.centre;
    let held = f64::from(ground.moisture(CellPos::under(x, z))) / 255.0;
    let wet = ((held - DRIES) / (STICKS - DRIES)).max(found.water_depth.value() / WETS);
    (Meters::new(mud), wet.clamp(0.0, 1.0))
}

/// The whole of `x`, up to 65,535.
fn whole(x: f64) -> u16 {
    (0..16).rev().fold(0, |n: u16, bit| {
        let more = n | (1 << bit);
        if f64::from(more) <= x { more } else { n }
    })
}

/// `part` of `total`, to a 65,535th; all of it from 1 on.
fn share(total: u64, part: f64) -> u64 {
    if part >= 1.0 {
        return total;
    }
    let part = u128::from(whole(part.max(0.0) * 65_535.0));
    u64::try_from(u128::from(total) * part / 65_535).unwrap_or(total)
}

/// The cells across the middle of a patch.
fn across(query: &PatchQuery) -> impl Iterator<Item = CellPos> + use<> {
    let [x, _, z] = query.centre.map(Meters::value);
    let [rx, _, rz] = query.right;
    let wide = query.width.value();
    let steps = u32::try_from((1..64).take_while(|n| f64::from(*n) * CELL.value() <= wide).count()).unwrap_or(0).max(1);
    let mut last = None;
    let all = (0..steps).map(move |n| {
        let at = ((f64::from(n) + 0.5) / f64::from(steps) - 0.5) * wide;
        CellPos::under(Meters::new(x + rx * at), Meters::new(z + rz * at))
    });
    all.filter(move |cell| last.replace(*cell) != Some(*cell))
}

#[cfg(test)]
mod tests;
