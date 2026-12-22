//! The part a bucket and a shovel share: a lip whose sweep cuts the bank's cells, and the soil it carries and lets go.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::{CellIndex, Stroke};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Meters, MetersPerSecond};

use crate::Load;
use crate::cutter::{f64_of, under_bank, whole};

/// A lip and the soil behind it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Scoop {
    /// Its number in the terrain's commits.
    pub(crate) id: u32,
    pub(crate) load: Load,
    stroke: Stroke,
    /// The lip's two ends, in the body's frame.
    pub(crate) ends: [DVec3; 2],
    /// The lip's ends (world) when the step began, where it is in the ground.
    before: Option<[DVec3; 2]>,
    /// Commits made, for their order.
    sub: u32,
    /// How wet the soil it carries is, and what it cut last, saturation 0 to 1.
    pub(crate) wet: f64,
    cut_wet: f64,
}

impl Scoop {
    pub(crate) fn new(id: u32, load: Load, ends: [DVec3; 2]) -> Self {
        Self { id, load, stroke: Stroke::new(CELL), ends, before: None, sub: 0, wet: 0.0, cut_wet: 0.0 }
    }

    /// The lip's two ends now, world.
    pub(crate) fn ends_now(&self, world: &World) -> Option<[DVec3; 2]> {
        let pose = world.pose(self.load.body())?;
        Some(self.ends.map(|e| pose.transform_point(e)))
    }

    /// The lip's middle and its velocity, world.
    pub(crate) fn lip(&self, world: &World) -> Option<(DVec3, DVec3)> {
        let [a, b] = self.ends_now(world)?;
        let (v, w) = world.velocity(self.load.body())?;
        let lip = (a + b) * 0.5;
        Some((lip, v + w.cross(lip - world.pose(self.load.body())?.position)))
    }

    /// Notes where the lip is as a step begins.
    pub(crate) fn note(&mut self, world: &World) {
        self.before = self.ends_now(world);
    }

    /// The height of `cell`'s bank as it stood before this pass, m: the lip lowers its own cell as it crosses it
    /// (`terrain.md` §9 risk 3).
    pub(crate) fn stood(&self, ground: &Ground, cell: CellPos) -> f64 {
        let units = ground.solid_units(cell) + self.stroke.removed(CellIndex { x: cell.x, z: cell.z });
        f64_of(units) * UNIT.value()
    }

    /// The cuts the lip's edge made over the step, from where it was to where it is, as the terrain's commits. A lip out
    /// of the bank ends its stroke.
    pub(crate) fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let (Some(from), Some(to)) = (self.before.take(), self.ends_now(world)) else { return Vec::new() };
        let flat = |p: DVec3| [Meters::new(p.x), Meters::new(p.z)];
        let lip = whole(0.25 * (from[0].y + from[1].y + to[0].y + to[1].y) / UNIT.value());
        let depth = |at: CellIndex| ground.solid_units(CellPos::new(at.x, at.z)) - lip;
        let cells = self.stroke.sweep([flat(from[0]), flat(from[1])], [flat(to[0]), flat(to[1])], depth);
        if cells.is_empty() && !under_bank(ground, &from) && !under_bank(ground, &to) {
            self.stroke = Stroke::new(CELL);
        }
        let units: i64 = cells.iter().map(|(_, n)| n).sum();
        if units > 0 {
            let wet = |at: &CellIndex| f64::from(ground.moisture(CellPos::new(at.x, at.z))) / 255.0;
            self.cut_wet = cells.iter().map(|(at, n)| wet(at) * f64_of(*n)).sum::<f64>() / f64_of(units);
        }
        cells.into_iter().map(|(at, units)| self.commit(Edit::Cut { cell: CellPos::new(at.x, at.z), units })).collect()
    }

    /// Takes in `soil`, as wet as `wet`, or as what it cut last. False, and nothing moved, as [`Load::fill`].
    pub(crate) fn fill(&mut self, world: &mut World, soil: &mut Ledger, wet: Option<f64>) -> bool {
        let (has, more) = (self.load.soil().mass().value(), soil.mass().value());
        if !self.load.fill(world, soil) {
            return false;
        }
        if has + more > 0.0 {
            self.wet = (self.wet * has + wet.unwrap_or(self.cut_wet) * more) / (has + more);
        }
        true
    }

    /// Lets go `ticks` of the load (or all it has) from the lip's middle at the lip's velocity, as parcels in flight, one
    /// commit a kind.
    pub(crate) fn pour(&mut self, world: &mut World, ticks: u64) -> Vec<Commit> {
        let Some((lip, speed)) = self.lip(world) else { return Vec::new() };
        let out = self.load.pour(world, ticks);
        let mut commits = Vec::new();
        for kind in SoilKind::ALL {
            let mut left = out.ticks(kind);
            while left > 0 {
                let n = u32::try_from(left).unwrap_or(u32::MAX);
                left -= u64::from(n);
                commits.push(self.commit(Edit::Launch {
                    kind,
                    ticks: n,
                    position: lip.to_array().map(Meters::new),
                    velocity: speed.to_array().map(MetersPerSecond::new),
                }));
            }
        }
        commits
    }

    const fn commit(&mut self, edit: Edit) -> Commit {
        self.sub = self.sub.wrapping_add(1);
        Commit { body: self.id, sub: self.sub, edit }
    }
}
