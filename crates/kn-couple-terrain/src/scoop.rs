//! The part a bucket and a shovel share: a lip whose sweep cuts the bank's cells and takes up what lies loose on them, and the soil it
//! carries and lets go.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::{CellIndex, Passed, Stroke};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Meters, MetersPerSecond};

use crate::Load;
use crate::cutter::{f64_of, forward, high, under_bank, whole};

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

    /// The cuts the lip's edge made over the step, from where it was to where it is, as the terrain's commits; and what lay loose on the
    /// ground over its path, where it goes forward with its face up. A lip out of the bank ends its stroke.
    pub(crate) fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let (Some(from), Some(to)) = (self.before.take(), self.ends_now(world)) else { return Vec::new() };
        let flat = |p: DVec3| [Meters::new(p.x), Meters::new(p.z)];
        // Tilted, it goes deeper at one end than at the other.
        let mean = [(from[0] + to[0]) * 0.5, (from[1] + to[1]) * 0.5];
        let lip = |cell: CellPos| whole(high(mean, cell) / UNIT.value());
        let depth = |at: CellIndex| {
            let cell = CellPos::new(at.x, at.z);
            ground.solid_units(cell) - lip(cell)
        };
        let cells = self.stroke.pass([flat(from[0]), flat(from[1])], [flat(to[0]), flat(to[1])], depth);
        let cuts = cells.iter().any(|p| p.units > 0);
        let gathers = self.gathers(world, [from, to]);
        let loose = |p: &Passed| {
            let cell = CellPos::new(p.at.x, p.at.z);
            let part = u16::try_from(whole(p.share.clamp(0.0, 1.0) * f64::from(u16::MAX))).unwrap_or(u16::MAX);
            (gathers && ground.loose_deep(cell) > Meters::ZERO).then_some((cell, part))
        };
        let heaped: Vec<(CellPos, u16)> = cells.iter().filter_map(loose).collect();
        if !cuts && heaped.is_empty() && !under_bank(ground, &from) && !under_bank(ground, &to) {
            self.stroke = Stroke::new(CELL);
        }
        // Each cell's moisture, by the height taken off it.
        let mut wet = [0.0; 2];
        let mut meets = |cell: CellPos, high: f64| {
            let s = f64::from(ground.moisture(cell)) / 255.0;
            wet = [wet[0] + s * high, wet[1] + high];
        };
        for p in &cells {
            meets(CellPos::new(p.at.x, p.at.z), f64_of(p.units) * UNIT.value());
        }
        for &(cell, part) in &heaped {
            meets(cell, ground.loose_deep(cell).value() * f64::from(part) / f64::from(u16::MAX));
        }
        if wet[1] > 0.0 {
            self.cut_wet = wet[0] / wet[1];
        }
        let mut out: Vec<Commit> =
            heaped.into_iter().map(|(cell, part)| self.commit(Edit::Scoop { cell, floor: lip(cell), part })).collect();
        for p in cells.into_iter().filter(|p| p.units > 0) {
            out.push(self.commit(Edit::Cut { cell: CellPos::new(p.at.x, p.at.z), units: p.units }));
        }
        out
    }

    /// Whether what the lip passes under runs onto its floor: it goes forward, from `from` to `to`, and its face looks up or ahead.
    fn gathers(&self, world: &World, [from, to]: [[DVec3; 2]; 2]) -> bool {
        let ahead = forward(to);
        let face = world.pose(self.load.body()).map_or(DVec3::ZERO, |p| p.rotation * DVec3::Y);
        ((to[0] + to[1]) - (from[0] + from[1])).dot(ahead) > 0.0 && face.dot(ahead + DVec3::Y) > 0.0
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
        self.pour_along(world, ticks, (1, Meters::ZERO))
    }

    /// [`Self::pour`] at `places` even along the lip, `over` ahead of it.
    pub(crate) fn pour_along(&mut self, world: &mut World, ticks: u64, (places, over): (u32, Meters)) -> Vec<Commit> {
        let (Some((_, speed)), Some([a, b])) = (self.lip(world), self.ends_now(world)) else { return Vec::new() };
        let (mut out, over) = (self.load.pour(world, ticks), forward([a, b]) * over.value());
        let mut commits = Vec::new();
        for i in 0..places {
            let lip = a + over + (b - a) * ((f64::from(i) + 0.5) / f64::from(places));
            let here = out.take(out.total() / u64::from(places - i));
            for kind in SoilKind::ALL {
                let mut left = here.ticks(kind);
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
        }
        commits
    }

    const fn commit(&mut self, edit: Edit) -> Commit {
        self.sub = self.sub.wrapping_add(1);
        Commit { body: self.id, sub: self.sub, edit }
    }
}
