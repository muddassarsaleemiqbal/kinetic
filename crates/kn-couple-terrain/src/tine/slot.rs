//! A tine through one step (`terrain.md` §4.2 C and D, §6.5).
//!
//! Its resistance is one row capped at the soil's failure load on it (as a bucket's or a blade's, [`Cutter`]): for a
//! ripper's shank, Godwin and Spoor's two failures, a crescent to the surface over a lateral flow round the shank below
//! their critical depth (`kn_terrain_tool::rip`); for a plough's body, the share's cut with the mouldboard turning the
//! slice and the landside's friction (`kn_terrain_tool::plough`). The plough's lateral force, the turned slice
//! pressing the body toward the land, is carried by the landside against the furrow wall: both act on the one body,
//! equal and opposite, so neither enters the solve, and the landside's friction is in the draft already.
//!
//! The depth the failure load is found with is the bank's as it stood before this stroke: the stroke records what it
//! has taken from each cell, and the cell the lip is in is lowered as the lip crosses it, so the bank's height there
//! now would make the load fall and rise at every cell, a sawtooth no soil has (`terrain.md` §9 risk 3).
//!
//! Each step the cells its lip swept are cut, by the share of each cell's area swept (a shank narrower than a cell
//! takes that share of the cell's column; [`Stroke`]), and forget the pressure they carried, `κ → 0`. The soil cut
//! comes back from the terrain to the tine's ledger and is laid down again the step after, every tick of it, on the
//! cells it came from in proportion to what each gave: in place for a shank ([`Throw::InPlace`]), the fractured strip
//! standing swelled where it was; thrown one furrow's width aside for a plough ([`Throw::Turned`]). It lies as loose
//! soil, at its loose density, and the design's lighter form, swelled bank at `κ = 0`, waits on the fill layer
//! (`docs/decisions.md` §148).

use kn_math::DVec3;
use kn_physics::{BodyId, JointError, World};
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::{CellIndex, Cut, PloughBody, Stroke, Tool, cut, plough, rip};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians};

use crate::Cutter;
use crate::cutter::{centre, f64_of, forward, whole};

/// Below this speed the tine is taken as still.
const STILL: f64 = 1e-6;

/// Where a tine lays the ground it broke.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Throw {
    /// Back where it was: a ripper's shank, which fractures the ground and lifts it, swelled, in place.
    InPlace,
    /// Turned over to one side: a plough's body, whose mouldboard turns the slice through `turn` and lays it `side`
    /// along the lip (positive from its first end toward its second), a furrow's width over.
    Turned {
        /// The mouldboard's turning angle `ψ`.
        turn: Radians,
        /// How far along the lip the slice lands.
        side: Meters,
    },
}

/// A tine on a body.
#[derive(Clone, Debug, PartialEq)]
pub struct Tine {
    id: u32,
    body: BodyId,
    cutter: Cutter,
    stroke: Stroke,
    /// The lip's two ends, in the body's frame.
    ends: [DVec3; 2],
    /// The rake of its face.
    rake: Radians,
    throw: Throw,
    /// The lip's ends (world) when the step began.
    before: Option<[DVec3; 2]>,
    /// Soil the terrain cut for it, to lay back.
    cut: Ledger,
    /// The cells it cut last step and the units each gave: where that soil goes back.
    from: Vec<(CellPos, i64)>,
    sub: u32,
}

impl Tine {
    /// A tine on `body`, numbered `id` in the terrain's commits: its lip from `ends[0]` to `ends[1]` (the body's frame),
    /// its face at `rake`, laying the ground it breaks by `throw`.
    ///
    /// # Errors
    ///
    /// As [`Cutter::new`]'s.
    pub fn new(
        world: &mut World,
        (body, id): (BodyId, u32),
        ends: [DVec3; 2],
        rake: Radians,
        throw: Throw,
    ) -> Result<Self, JointError> {
        let cutter = Cutter::new(world, body, (ends[0] + ends[1]) * 0.5, forward(ends))?;
        Ok(Self {
            id,
            body,
            cutter,
            stroke: Stroke::new(CELL),
            ends,
            rake,
            throw,
            before: None,
            cut: Ledger::default(),
            from: Vec::new(),
            sub: 0,
        })
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// The resisting row.
    #[must_use]
    pub const fn cutter(&self) -> &Cutter {
        &self.cutter
    }

    /// The draft the bank carried over the last step: the row's force.
    #[must_use]
    pub fn draft(&self, world: &World) -> Newtons {
        self.cutter.draft(world)
    }

    /// Soil it cut that is still to be laid back.
    #[must_use]
    pub const fn held(&self) -> &Ledger {
        &self.cut
    }

    fn ends_now(&self, world: &World) -> Option<[DVec3; 2]> {
        let pose = world.pose(self.body)?;
        Some([pose.transform_point(self.ends[0]), pose.transform_point(self.ends[1])])
    }

    /// Phase 1: sets the tine's row for the coming step from the soil's failure load on it, and notes where its lip
    /// is. False where the world refused the row.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        let found = self.force(world, ground);
        self.before = self.ends_now(world);
        let ahead = self.before.map_or(DVec3::X, forward);
        self.cutter.prepare(world, ahead, found.as_ref())
    }

    /// The failure load for the coming step as a cut (draft and vertical); `None` where the tine is still or out of
    /// the bank.
    fn force(&self, world: &World, ground: &Ground) -> Option<Cut> {
        let [a, b] = self.ends_now(world)?;
        let (v, w) = world.velocity(self.body)?;
        let centre = world.pose(self.body)?.position;
        let mid = (a + b) * 0.5;
        let speed = (v + w.cross(mid - centre)).dot(forward([a, b]));
        if speed.is_nan() || speed < STILL {
            return None;
        }
        let tip = self.cutter.ahead(world)?;
        let cell = CellPos::under(Meters::new(tip.x), Meters::new(tip.z));
        let stood = ground.solid_units(cell) + self.stroke.removed(CellIndex { x: cell.x, z: cell.z });
        let depth = f64_of(stood) * UNIT.value() - tip.y;
        if depth.is_nan() || depth <= 0.0 {
            return None;
        }
        let below = ground.original_units(cell) - whole(tip.y / UNIT.value());
        let kind = ground.strata(cell).and_then(|s| s.kind_at(below.max(0))).unwrap_or(SoilKind::Loam);
        let soil = kind.params();
        let density = soil.bank_density.value();
        let g = world.settings().gravity.length();
        let tool = Tool {
            rake: self.rake,
            depth: Meters::new(depth),
            width: Meters::new((b - a).length()),
            crescents: true,
            unit_weight: PascalsPerMeter::new(density * g),
            cohesion: soil.cohesion,
            friction: soil.friction,
            tool_friction: soil.steel_friction,
            adhesion: soil.adhesion,
            surcharge: Pascals::new(0.0),
            density: KilogramsPerCubicMeter::new(density),
            speed: MetersPerSecond::new(speed),
        };
        let (draft, vertical) = match self.throw {
            Throw::InPlace => rip(&tool).map(|r| (r.draft, r.vertical))?,
            Throw::Turned { turn, .. } => plough(&PloughBody { share: tool, turn }).map(|p| (p.draft, p.vertical))?,
        };
        (draft.value() > 0.0).then(|| Cut {
            plane: cut(&tool).map_or(Radians::new(0.0), |c| c.plane),
            force: draft,
            draft,
            vertical,
        })
    }

    /// Phase 3: the lip's cuts, the cells it broke forgetting their load, and the soil cut last step laid back.
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let mut out = self.lay_back();
        if let (Some(from), Some(to)) = (self.before.take(), self.ends_now(world)) {
            let flat = |p: DVec3| [Meters::new(p.x), Meters::new(p.z)];
            let lip = whole(0.5 * (to[0].y + to[1].y) / UNIT.value());
            let depth = |at: CellIndex| ground.solid_units(CellPos::new(at.x, at.z)) - lip;
            let shift = match self.throw {
                Throw::InPlace => DVec3::ZERO,
                Throw::Turned { side, .. } => (to[1] - to[0]).normalize_or_zero() * side.value(),
            };
            for (at, units) in self.stroke.sweep([flat(from[0]), flat(from[1])], [flat(to[0]), flat(to[1])], depth) {
                let cell = CellPos::new(at.x, at.z);
                out.push(Edit::Cut { cell, units });
                out.push(Edit::Loosen { cell });
                let c = centre(cell) + shift;
                self.from.push((CellPos::under(Meters::new(c.x), Meters::new(c.z)), units));
            }
        }
        out.into_iter()
            .map(|edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            })
            .collect()
    }

    /// The soil held, laid on the cells it came from (shifted by the throw), each in proportion to the units it gave,
    /// every tick.
    fn lay_back(&mut self) -> Vec<Edit> {
        let from = core::mem::take(&mut self.from);
        let mut out = Vec::new();
        let total: i64 = from.iter().map(|(_, u)| *u).sum();
        if self.cut.total() == 0 || total <= 0 {
            return out;
        }
        let held = self.cut.take(self.cut.total());
        for kind in SoilKind::ALL {
            let mut ticks = u128::from(held.ticks(kind));
            let mut left = u128::try_from(total).unwrap_or(1);
            for (cell, units) in &from {
                let u = u128::try_from(*units).unwrap_or(0).min(left);
                let part = if u == left { ticks } else { ticks * u / left.max(1) };
                ticks -= part;
                left -= u;
                let mut part = u64::try_from(part).unwrap_or(u64::MAX);
                while part > 0 {
                    let n = u32::try_from(part).unwrap_or(u32::MAX);
                    part -= u64::from(n);
                    out.push(Edit::Deposit { cell: *cell, kind, ticks: n });
                }
            }
        }
        out
    }

    /// Lifts the tine clear of the ground for the coming step, ending its pass: its row resists nothing and it cuts
    /// nothing. False where the world refused the row.
    pub fn raise(&mut self, world: &mut World) -> bool {
        self.before = None;
        // A pass ends: the next one, over ground this one broke, is a stroke of its own.
        self.stroke = Stroke::new(CELL);
        let ahead = self.ends_now(world).map_or(DVec3::X, forward);
        self.cutter.prepare(world, ahead, None)
    }

    /// Phase 4: takes in `soil` the terrain cut for this tine, to lay back next step.
    pub fn fill(&mut self, soil: &mut Ledger) -> bool {
        self.cut.absorb(soil)
    }
}
