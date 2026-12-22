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
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_tool::{Cut, Tool, cut};
use kn_terrain_world::{CellPos, UNIT};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians, SquareMeters};

use super::mouth::Mouth;
use crate::cutter::{forward, whole};
use crate::scoop::Scoop;
use crate::{Cutter, Load, Teeth};

/// Below this speed the lip is taken as still: its cut has no direction to resist.
const STILL: f64 = 1e-6;

/// A tool with a lip that cuts and a floor that carries what it cut.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bucket {
    scoop: Scoop,
    cutter: Cutter,
    /// The rake of its face.
    rake: Radians,
    /// Its mouth, where it is open.
    #[serde(default)]
    mouth: Option<Mouth>,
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
        Ok(Self { scoop: Scoop::new(id, load, ends), cutter, rake, mouth: None, teeth: None })
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.scoop.id
    }

    /// The soil it carries.
    #[must_use]
    pub const fn load(&self) -> &Load {
        &self.scoop.load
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

    /// After the world's step: what rock has struck its teeth with; gives how many have snapped off ([`Teeth::that_snap`]).
    pub fn strike(&mut self, world: &World) -> usize {
        let Some(ends) = self.scoop.ends_now(world) else { return 0 };
        self.teeth.as_mut().map_or(0, |t| t.strike(world, self.scoop.load.body(), ends, forward(ends)))
    }

    /// Phase 1: sets the cutting row for the coming step from the ground half a step ahead of the lip, and notes
    /// where the lip is. False where the world refused the row.
    pub fn prepare(&mut self, world: &mut World, ground: &kn_terrain_world::World) -> bool {
        let found = self.cut_ahead(world, ground);
        self.scoop.note(world);
        let advance = found.map_or(DVec3::X, |(_, a)| a);
        self.cutter.prepare(world, advance, found.as_ref().map(|(c, _)| c))
    }

    /// The cut half a step ahead of the lip, and its forward direction; `None` where the lip is out of the bank or
    /// not advancing.
    fn cut_ahead(&mut self, world: &World, ground: &kn_terrain_world::World) -> Option<(Cut, DVec3)> {
        let ahead = self.cutter.ahead(world)?;
        let [a, b] = self.scoop.ends_now(world)?;
        let ahead_of = forward([a, b]);
        let speed = self.scoop.lip(world)?.1.dot(ahead_of);
        if speed.is_nan() || speed < STILL {
            return None;
        }
        let cell = CellPos::under(Meters::new(ahead.x), Meters::new(ahead.z));
        let depth = self.scoop.stood(ground, cell) - ahead.y;
        if depth.is_nan() || depth <= 0.0 {
            return None;
        }
        let kind = ground.kind_at(cell, whole(ahead.y / UNIT.value()))?;
        let soil = ground.condition(cell).soil(kind, Meters::new(depth));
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
        self.scoop.commits(world, ground)
    }

    /// Phase 4: takes in `soil` the terrain cut for this bucket. False, and nothing moved, as [`Load::fill`].
    pub fn fill(&mut self, world: &mut World, soil: &mut Ledger) -> bool {
        self.scoop.fill(world, soil, None)
    }

    /// Takes in `soil` from elsewhere than its own cut, `wet` (saturation, 0 to 1). False, and nothing moved, as
    /// [`Load::fill`].
    pub fn lade(&mut self, world: &mut World, soil: &mut Ledger, wet: f64) -> bool {
        self.scoop.fill(world, soil, Some(wet.clamp(0.0, 1.0)))
    }

    /// Opens its mouth, for [`Self::discharge`]: `inside` is the steel its soil touches.
    pub fn open(&mut self, inside: SquareMeters) {
        self.mouth = Some(Mouth::new(inside));
    }

    /// Phase 5, for a bucket whose mouth is open: lets go what its tilt and its shaking bring over the lip in the step
    /// just taken (the module `mouth`), as parcels in flight. Call it every step.
    pub fn discharge(&mut self, world: &mut World) -> Vec<Commit> {
        let across = Meters::new((self.scoop.ends[1] - self.scoop.ends[0]).length());
        let toward = forward(self.scoop.ends);
        let Some(mouth) = &mut self.mouth else { return Vec::new() };
        let ticks = mouth.lets_go(world, &self.scoop.load, self.scoop.wet, (toward, across));
        if ticks > 0 { self.scoop.pour(world, ticks) } else { Vec::new() }
    }

    /// Phase 5: tips `ticks` of the load (or all it has) straight into another carrier held under the bucket, and
    /// returns them, for that carrier's [`Load::fill`]: no parcels fly, so the soil's fall to the carrier's floor is
    /// not followed, and it leaves at the bucket's own velocity at the load's centre, as [`Load::pour`] has it.
    pub fn tip(&mut self, world: &mut World, ticks: u64) -> Ledger {
        self.scoop.load.pour(world, ticks)
    }

    /// Phase 5: pours `ticks` of the load (or all it has) from the lip's middle at the lip's velocity, as parcels in
    /// flight, one commit a kind.
    pub fn pour(&mut self, world: &mut World, ticks: u64) -> Vec<Commit> {
        self.scoop.pour(world, ticks)
    }
}
