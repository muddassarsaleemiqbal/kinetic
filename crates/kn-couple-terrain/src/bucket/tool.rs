//! A bucket through one step, in the terrain step's phases (`terrain.md` §6.5):
//! 1. [`Bucket::prepare`] reads the ground half a step ahead of the lip and sets its cutting row to the cut found
//!    there (Reece's draft, `kn_terrain_tool::cut`, for the soil kind at the lip's depth under the macro ground).
//!    ([`super::dig`]: strip by strip, through loose soil too, against what it has in it already).
//!    A lip cuts only as it advances: along its face's forward direction, `+y × (ends[1] − ends[0])`, level; a lip
//!    pressed down, lifted or drawn back cuts nothing, as Reece's wedge forms only ahead of an advancing face;
//! 2. the multibody world steps;
//! 3. [`Bucket::commits`] sweeps the lip's edge from where it was to where it is (`kn_terrain_tool::Stroke`) and
//!    hands each cell's cut to the terrain as an [`Edit::Cut`] and what lay loose on it as an [`Edit::Scoop`], numbered by the bucket's body and its own order, so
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
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_tool::{Cut, heaped_volume};
use kn_terrain_world::CELL;
use kn_units::{CubicMeters, Meters, Newtons, Radians, SquareMeters};

use super::dig::{self, Way};
use super::mouth::Mouth;
use crate::cutter::{forward, share};
use crate::load::Aboard;
use crate::scoop::Scoop;
use crate::{Cutter, Load, Teeth};

/// Drawn back faster than this, m/s, the lip cuts nothing.
const STILL: f64 = 1e-6;
/// How far past full a heaped bucket goes before what is over runs off it at once.
const SPILLS: f64 = 1.01;
/// Rock's friction on its steel floor, as the ground's stones have it (`crate::boulders`).
const ROCK_ON_STEEL: f64 = 0.6;
/// How many places along its lip that runs off at.
const SPREADS: u32 = 8;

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
    /// The row that holds its lip up as it is pressed down, and the lip's thickness, none for a knife's.
    under: ExternalRowId,
    thick: Meters,
    /// The loose soil it holds, heaped; none for one that no soil spills from.
    holds: Option<CubicMeters>,
    /// What the roots its lip drags hold it with, N, and where along it ([`Self::snag`]).
    #[serde(default)]
    snags: Option<(f64, f64)>,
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
        let point = world.pose(body).ok_or(JointError::NoSuchBody)?.transform_point(lip);
        let side = RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO };
        let under = world.add_external_row(&[side], ExternalKind::Resist { cap: 0.0, rate: 0.0 })?;
        let (scoop, thick) = (Scoop::new(id, load, ends), Meters::ZERO);
        Ok(Self { scoop, cutter, rake, mouth: None, teeth: None, under, thick, holds: None, snags: None })
    }

    /// The same bucket with a lip `thick`, which bears on the ground it is pressed down on, that holds `struck` level with its sides and a
    /// heap over that ([`heaped_volume`], ISO 7451): what is more runs over its lip.
    #[must_use]
    pub fn of(self, thick: Meters, struck: CubicMeters) -> Self {
        let [across, back] = self.scoop.load.floor().map(Meters::new);
        self.holding(thick, heaped_volume(struck, across, back))
    }

    /// The same bucket with a lip `thick` that holds `heaped`: a loader's, whose heap ISO 7546 has half as steep as a digger's.
    #[must_use]
    pub const fn holding(mut self, thick: Meters, heaped: CubicMeters) -> Self {
        self.thick = thick;
        self.holds = Some(heaped);
        self
    }

    /// How full it is, 0 to 1; none for one with no end to what it holds.
    #[must_use]
    pub fn full(&self) -> Option<f64> {
        self.holds.map(|v| self.scoop.load.volume() / v.value().max(1e-9))
    }

    /// The way its lip goes and its two ends, where it goes forward with its face up or ahead: what it runs under goes in.
    pub(crate) fn gathering(&self, world: &World) -> Option<(DVec3, [DVec3; 2])> {
        let ends = self.scoop.ends_now(world)?;
        let ahead = forward(ends);
        let face = world.pose(self.scoop.load.body())?.rotation * DVec3::Y;
        let on = self.scoop.lip(world)?.1.dot(ahead) > 0.0 && face.dot(ahead + DVec3::Y) > 0.0;
        on.then_some((ahead, ends))
    }

    /// Its lip's two ends and how fast it goes forward, m/s.
    pub(crate) fn going(&self, world: &World) -> Option<([DVec3; 2], f64)> {
        let ends = self.scoop.ends_now(world)?;
        Some((ends, self.scoop.lip(world)?.1.dot(forward(ends))))
    }

    /// What roots hold its lip with from the next [`Self::prepare`] on, N, and where along it, 0 to 1 ([`crate::Rooted`]).
    pub(crate) const fn snag(&mut self, held: Option<(f64, f64)>) {
        self.snags = held;
    }

    /// Whether it has room for `more` m³.
    pub(crate) fn takes(&self, more: f64) -> bool {
        self.holds.is_none_or(|v| self.scoop.load.volume() + more <= v.value())
    }

    /// Takes in `stone`, moving at `velocity`. False, and nothing moved, where its body takes no payload.
    pub(crate) fn take_stone(&mut self, world: &mut World, stone: Aboard, velocity: DVec3) -> bool {
        self.scoop.load.board(world, stone, velocity)
    }

    /// The next stone that has gone over its lip, still to be made a body, with where it is, just past the lip's middle, and the lip's speed.
    pub(crate) fn next_over(&self, world: &World) -> Option<(Aboard, DVec3, DVec3)> {
        let stone = *self.scoop.load.next_over()?;
        let (lip, speed) = self.scoop.lip(world)?;
        let ahead = forward(self.scoop.ends_now(world)?);
        Some((stone, lip + ahead * (stone.half.length() + 0.5 * CELL.value()), speed))
    }

    /// Forgets that stone: it is a body now.
    pub(crate) fn went_over(&mut self) {
        self.scoop.load.went_over();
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
        let way = self.way(world);
        let found = way.as_ref().and_then(|w| self.cut_ahead(world, ground, w));
        let bears = way.map_or(0.0, |w| dig::bears(ground, &w, self.thick, |c| self.scoop.stood(ground, c)));
        self.scoop.note(world);
        let body = self.scoop.load.body();
        let held = world.pose(body).is_some_and(|p| {
            let [a, b] = self.scoop.ends;
            let side =
                RowSide::Body { body, force: DVec3::Y, point: p.transform_point((a + b) * 0.5), moment: DVec3::ZERO };
            world.set_external_row_sides(self.under, &[side])
                && world.set_external_row(self.under, ExternalKind::Resist { cap: bears, rate: 0.0 })
        });
        let advance = found.map_or(DVec3::X, |(_, a)| a);
        self.cutter.prepare(world, advance, found.as_ref().map(|(c, _)| c)) && held
    }

    /// The lip's way from where it will be half a step on.
    fn way(&self, world: &World) -> Option<Way> {
        let [a, b] = self.scoop.ends_now(world)?;
        let on = self.cutter.ahead(world)? - (a + b) * 0.5;
        let ahead = forward([a, b]);
        let gravity = world.settings().gravity.length();
        let load = &self.scoop.load;
        Some(Way {
            ends: [a + on, b + on],
            ahead,
            speed: self.scoop.lip(world)?.1.dot(ahead),
            rake: self.rake,
            face: load.floor()[1].min(load.floor()[0]),
            carries: load.soil().mass().value() * gravity,
            gravity,
        })
    }

    /// The cut half a step ahead of the lip, and its forward direction; `None` where the lip is out of the ground or
    /// drawn back.
    fn cut_ahead(&mut self, world: &World, ground: &kn_terrain_world::World, way: &Way) -> Option<(Cut, DVec3)> {
        // One held still by the bank is held on by it: let go, it would lurch ahead every other step.
        if way.speed.is_nan() || way.speed < -STILL {
            return None;
        }
        let found = dig::dig(ground, way, |c| self.scoop.stood(ground, c));
        let [a, b] = self.scoop.ends;
        let (soil, place) = found.as_ref().map_or((0.0, 0.5), |f| (f.cut.draft.value(), f.at));
        let (held, at) = self.snags.unwrap_or((0.0, 0.5));
        let mut cut = match found {
            Some(found) => {
                let mut cut = found.cut;
                if let (Some(teeth), Some((tool, kind, share))) = (&mut self.teeth, found.bank) {
                    let own = Newtons::new((self.cutter.draft(world).value() - held).max(0.0));
                    cut = teeth.bite((&tool, kind, share), own, world.settings().step, cut);
                }
                cut
            }
            None if held > 0.0 => Cut {
                plane: Radians::new(0.0),
                force: Newtons::new(held),
                draft: Newtons::ZERO,
                vertical: Newtons::ZERO,
            },
            None => return None,
        };
        // The roots' pull with the soil's, each where it is along the lip.
        self.cutter.hold_at(a + (b - a) * ((soil * place + held * at) / (soil + held).max(1e-9)));
        cut.draft += Newtons::new(held);
        Some((cut, way.ahead))
    }

    /// Phase 3: the cuts the lip's edge made over the step, from where it was to where it is, and what it took up loose, as the
    /// terrain's commits; and what runs over the lip of a bucket heaped as high as it goes. A lip out of the bank ends its stroke.
    pub fn commits(&mut self, world: &mut World, ground: &kn_terrain_world::World) -> Vec<Commit> {
        let mut out = self.scoop.commits(world, ground);
        if let Some(full) = self.full().filter(|&f| f > SPILLS) {
            let over = share(self.scoop.load.soil().total(), 1.0 - 1.0 / full);
            out.extend(self.scoop.pour_along(world, over, (SPREADS, CELL)));
        }
        out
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
        let slides = |up: DVec3, ahead: DVec3| up.dot(ahead) > ROCK_ON_STEEL * up.y;
        if self.scoop.load.soil().total() == 0
            && let (Some(pose), Some(ends)) = (world.pose(self.scoop.load.body()), self.scoop.ends_now(world))
            && slides(pose.rotation * DVec3::Y, forward(ends))
        {
            let _ = self.scoop.load.pour(world, 0);
        }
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
