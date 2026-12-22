//! A bucket through one step, in the terrain step's phases (`terrain.md` §6.5):
//! 1. [`Bucket::prepare`] reads the ground half a step ahead of the lip and sets its cutting row to the cut found
//!    there (Reece's draft, `kn_terrain_tool::cut`, for the soil kind at the lip's depth under the macro ground).
//!    A lip cuts only as it advances: along its face's forward direction, `+y × (ends[1] − ends[0])`, level; a lip
//!    pressed down, lifted or drawn back cuts nothing, as Reece's wedge forms only ahead of an advancing face;
//! 2. the multibody world steps;
//! 3. [`Bucket::commits`] sweeps the lip's edge from where it was to where it is (`kn_terrain_tool::Stroke`) and
//!    hands each cell's cut to the terrain as an [`Edit::Cut`], numbered by the bucket's body and its own order, so
//!    the terrain applies every tool's cuts in one order on any number of threads;
//! 4. the soil the terrain took for the bucket ([`kn_terrain::Terrain::take_cut`]) goes into its load,
//!    [`Bucket::fill`], at rest, so the body pays the momentum to carry it;
//! 5. [`Bucket::pour`] lets soil go as parcels in flight from the lip at the lip's own velocity.
//!
//! A stroke is one pass through the ground: it starts when the lip first meets the bank and ends when the lip is
//! out of it or gone from there, so each pass finds each cell's depth at its own first contact. The cut's depth is the
//! bank's as it stood before the pass: read as the lip has just cut it, it would fall to nothing across every cell and
//! spring back at the next, a sawtooth no soil has and half of Reece's draft.

use kn_math::DVec3;
use kn_physics::{BodyId, JointError, World};
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::{CellIndex, Cut, Stroke, Tool, cut};
use kn_terrain_world::{CELL, CellPos, UNIT};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians};

use crate::cutter::{f64_of, forward, under_bank, whole};
use crate::{Cutter, Load, Teeth};

/// Below this speed the lip is taken as still: its cut has no direction to resist.
const STILL: f64 = 1e-6;

/// A tool with a lip that cuts and a floor that carries what it cut.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bucket {
    /// Its number in the terrain's commits.
    id: u32,
    cutter: Cutter,
    load: Load,
    stroke: Stroke,
    /// The lip's two ends, in the body's frame.
    ends: [DVec3; 2],
    /// The rake of its face.
    rake: Radians,
    /// The lip's ends (world) when the step began, where it is in the ground.
    before: Option<[DVec3; 2]>,
    /// Commits made, for their order.
    sub: u32,
    /// Its teeth, where they wear.
    #[serde(default)]
    teeth: Option<Teeth>,
}

impl Bucket {
    /// A bucket on `body`, numbered `id` in the terrain's commits: its lip from `ends[0]` to `ends[1]` (the body's
    /// frame) with its face at `rake` from the horizontal, and its load on the floor `floor` (as [`Load::new`]).
    ///
    /// # Errors
    ///
    /// [`JointError::NoSuchBody`] for a floor `Load::new` refuses; otherwise as [`Cutter::new`]'s.
    pub fn new(
        world: &mut World,
        (body, id): (BodyId, u32),
        ends: [DVec3; 2],
        rake: Radians,
        floor: (DVec3, Meters, Meters),
    ) -> Result<Self, JointError> {
        let lip = (ends[0] + ends[1]) * 0.5;
        let cutter = Cutter::new(world, body, lip, forward(ends))?;
        let load = Load::new(body, floor.0, floor.1, floor.2).ok_or(JointError::NoSuchBody)?;
        Ok(Self { id, cutter, load, stroke: Stroke::new(CELL), ends, rake, before: None, sub: 0, teeth: None })
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// The soil it carries.
    #[must_use]
    pub const fn load(&self) -> &Load {
        &self.load
    }

    /// The cutting row.
    #[must_use]
    pub const fn cutter(&self) -> &Cutter {
        &self.cutter
    }

    /// Fits it with `teeth`, or with an edge that never blunts for `None` (as built).
    pub const fn set_teeth(&mut self, teeth: Option<Teeth>) {
        self.teeth = teeth;
    }

    /// Its teeth, where it has some that wear.
    #[must_use]
    pub const fn teeth(&self) -> Option<&Teeth> {
        self.teeth.as_ref()
    }

    /// The lip's two ends now, world.
    fn ends_now(&self, world: &World) -> Option<[DVec3; 2]> {
        let pose = world.pose(self.load.body())?;
        Some([pose.transform_point(self.ends[0]), pose.transform_point(self.ends[1])])
    }

    /// Phase 1: sets the cutting row for the coming step from the ground half a step ahead of the lip, and notes
    /// where the lip is. False where the world refused the row.
    pub fn prepare(&mut self, world: &mut World, ground: &kn_terrain_world::World) -> bool {
        let found = self.cut_ahead(world, ground);
        self.before = self.ends_now(world);
        let advance = found.map_or(DVec3::X, |(_, a)| a);
        self.cutter.prepare(world, advance, found.as_ref().map(|(c, _)| c))
    }

    /// The cut half a step ahead of the lip, and its forward direction; `None` where the lip is out of the bank or
    /// not advancing.
    fn cut_ahead(&mut self, world: &World, ground: &kn_terrain_world::World) -> Option<(Cut, DVec3)> {
        let ahead = self.cutter.ahead(world)?;
        let [a, b] = self.ends_now(world)?;
        let (v, w) = world.velocity(self.load.body())?;
        let centre = world.pose(self.load.body())?.position;
        let lip = (a + b) * 0.5;
        let ahead_of = forward([a, b]);
        let speed = (v + w.cross(lip - centre)).dot(ahead_of);
        if speed.is_nan() || speed < STILL {
            return None;
        }
        let cell = CellPos::under(Meters::new(ahead.x), Meters::new(ahead.z));
        // The bank as it stood before this pass: the lip lowers its own cell as it crosses it (`terrain.md` §9 risk 3).
        let stood = ground.solid_units(cell) + self.stroke.removed(CellIndex { x: cell.x, z: cell.z });
        let depth = f64_of(stood) * UNIT.value() - ahead.y;
        if depth.is_nan() || depth <= 0.0 {
            return None;
        }
        let kind = ground.kind_at(cell, whole(ahead.y / UNIT.value()))?;
        let soil = kind.params();
        let density = soil.bank_density.value();
        let gravity = world.settings().gravity.length();
        let tool = Tool {
            rake: self.rake,
            depth: Meters::new(depth),
            width: Meters::new((b - a).length()),
            crescents: false,
            unit_weight: PascalsPerMeter::new(density * gravity),
            cohesion: soil.cohesion,
            friction: soil.friction,
            tool_friction: soil.steel_friction,
            adhesion: soil.adhesion,
            surcharge: Pascals::new(0.0),
            density: KilogramsPerCubicMeter::new(density),
            speed: MetersPerSecond::new(speed),
        };
        let mut found = cut(&tool)?;
        if let Some(teeth) = &mut self.teeth {
            found = teeth.bite((&tool, kind), self.cutter.draft(world), world.settings().step, found);
        }
        Some((found, ahead_of))
    }

    /// Phase 3: the cuts the lip's edge made over the step, from where it was to where it is, as the terrain's
    /// commits. A lip out of the bank ends its stroke.
    pub fn commits(&mut self, world: &World, ground: &kn_terrain_world::World) -> Vec<Commit> {
        let (Some(from), Some(to)) = (self.before.take(), self.ends_now(world)) else { return Vec::new() };
        let flat = |p: DVec3| [Meters::new(p.x), Meters::new(p.z)];
        let lip = whole(0.5 * (to[0].y + to[1].y) / UNIT.value());
        let depth = |at: CellIndex| ground.solid_units(CellPos::new(at.x, at.z)) - lip;
        let cells = self.stroke.sweep([flat(from[0]), flat(from[1])], [flat(to[0]), flat(to[1])], depth);
        if cells.is_empty() && !under_bank(ground, &from) && !under_bank(ground, &to) {
            self.stroke = Stroke::new(CELL);
        }
        cells
            .into_iter()
            .map(|(at, units)| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit: Edit::Cut { cell: CellPos::new(at.x, at.z), units } }
            })
            .collect()
    }

    /// Phase 4: takes in `soil` the terrain cut for this bucket. False, and nothing moved, as [`Load::fill`].
    pub fn fill(&mut self, world: &mut World, soil: &mut Ledger) -> bool {
        self.load.fill(world, soil)
    }

    /// Phase 5: tips `ticks` of the load (or all it has) straight into another carrier held under the bucket, and
    /// returns them, for that carrier's [`Load::fill`]: no parcels fly, so the soil's fall to the carrier's floor is
    /// not followed, and it leaves at the bucket's own velocity at the load's centre, as [`Load::pour`] has it.
    pub fn tip(&mut self, world: &mut World, ticks: u64) -> Ledger {
        self.load.pour(world, ticks)
    }

    /// Phase 5: pours `ticks` of the load (or all it has) from the lip's middle at the lip's velocity, as parcels in
    /// flight, one commit a kind.
    pub fn pour(&mut self, world: &mut World, ticks: u64) -> Vec<Commit> {
        let Some([a, b]) = self.ends_now(world) else { return Vec::new() };
        let Some((v, w)) = world.velocity(self.load.body()) else { return Vec::new() };
        let Some(centre) = world.pose(self.load.body()).map(|p| p.position) else { return Vec::new() };
        let lip = (a + b) * 0.5;
        let speed = v + w.cross(lip - centre);
        let out = self.load.pour(world, ticks);
        let mut commits = Vec::new();
        for kind in SoilKind::ALL {
            let mut left = out.ticks(kind);
            while left > 0 {
                let n = u32::try_from(left).unwrap_or(u32::MAX);
                left -= u64::from(n);
                self.sub = self.sub.wrapping_add(1);
                let m = |x: f64| Meters::new(x);
                let s = |x: f64| MetersPerSecond::new(x);
                commits.push(Commit {
                    body: self.id,
                    sub: self.sub,
                    edit: Edit::Launch {
                        kind,
                        ticks: n,
                        position: [m(lip.x), m(lip.y), m(lip.z)],
                        velocity: [s(speed.x), s(speed.y), s(speed.z)],
                    },
                });
            }
        }
        commits
    }
}
