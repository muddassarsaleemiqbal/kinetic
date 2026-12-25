//! A tine through one step (`terrain.md` §4.2 C and D, §6.5).
//!
//! Its resistance is one row capped at the soil's failure load on it (as a bucket's or a blade's, [`Cutter`]): for a
//! ripper's shank, Godwin and Spoor's two failures, a crescent to the surface over a lateral flow round the shank below
//! their critical depth (`kn_terrain_tool::rip`); for a plough's body, the share's cut with the mouldboard turning the
//! slice, or soil stuck to it pushing it along ([`super::board`]), and the landside's friction (`kn_terrain_tool::plough`). The plough's lateral force, the turned slice
//! pressing the body toward the land, is carried by the landside against the furrow wall: both act on the one body,
//! equal and opposite, so neither enters the solve, and the landside's friction is in the draft already.
//!
//! The depth the failure load is found with is the bank's as it stood before this stroke: the stroke records what it
//! has taken from each cell, and the cell the lip is in is lowered as the lip crosses it, so the bank's height there
//! now would make the load fall and rise at every cell, a sawtooth no soil has (`terrain.md` §9 risk 3).
//!
//! Loose soil over the bank weighs on it, and a lip above the bank goes through the loose soil alone ([`super::heap`]).
//!
//! Each step the cells its lip swept are cut, by the share of each cell's area swept (a shank narrower than a cell
//! takes that share of the cell's column; [`Stroke`]), and forget the pressure they carried, `κ → 0`. The soil cut
//! comes back from the terrain to the tine's ledger and is laid down again the step after, every tick of it, on the
//! cells it came from in proportion to what each gave: in place for a shank ([`Throw::InPlace`]), the fractured strip
//! standing swelled where it was; thrown one furrow's width aside for a plough ([`Throw::Turned`]). It falls as loose
//! soil and slides to rest; [`REST`] later, the lip gone on, it is ground again: tilled, at its loose density, with no
//! memory of a load (`κ = 0`, `terrain.md` §3.7; `docs/decisions.md` §148, §493), so the next wheel stands on it.

use kn_math::DVec3;
use kn_physics::{BodyId, JointError, World};
use kn_terrain::{Commit, Edit, dug};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::{CellIndex, Cut, Rotors, Stirred, Stroke, Tool, cut, rip};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians, RadiansPerSecond,
};

use super::stir::{self, Stirs};
use crate::cutter::{centre, f64_of, forward, high, whole};
use crate::{Cutter, Teeth};

use super::board::Board;
use super::heap::Heap;

/// Drawn back faster than this, m/s, the tine breaks nothing. One held still by the bank is held on by it (`crate::bucket`).
const STILL: f64 = 1e-6;

/// How long the soil laid on a cell lies loose before it is ground, s: sixty ticks of the relaxation that brings it to
/// rest (`terrain.md` §4.3), and the lip far enough on not to cut what it laid.
const REST: f64 = 1.0;

/// How far back a tine knows the floor it cut, and how closely, m.
const TRAIL: f64 = 1.0;
const PACE: f64 = 0.01;

/// Where a tine lays the ground it broke.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
        /// How long the mouldboard is along the slice's way over it.
        board: Meters,
    },
}

/// A tine on a body.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// The cells soil was laid on, in order, each with how long until it is ground, s.
    resting: Vec<(CellPos, f64)>,
    sub: u32,
    /// Its teeth, where they wear.
    #[serde(default)]
    teeth: Option<Teeth>,
    /// A power harrow's rotors in its place, where it has them.
    #[serde(default)]
    stirs: Option<Stirs>,
    /// Its mouldboard's rust and the soil stuck to it, where it is a plough's.
    #[serde(default)]
    board: Board,
    /// Where its lip has been over the last [`TRAIL`], every [`PACE`] of the way, world.
    #[serde(default)]
    trail: Vec<DVec3>,
    /// Whether it only breaks the ground, for a tool whose forces are found elsewhere.
    #[serde(default)]
    blank: bool,
    /// The failure load for the coming step, where it has looked ahead ([`Self::foresee`]) and not set it yet: never at the end of a step, so no save
    /// has it.
    #[serde(skip)]
    foreseen: Option<Option<Cut>>,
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
            resting: Vec::new(),
            sub: 0,
            teeth: None,
            stirs: None,
            board: Board::default(),
            trail: Vec::new(),
            blank: false,
            foreseen: None,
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

    /// Fits it with `teeth`, or with an edge that never blunts for `None` (as built).
    pub fn set_teeth(&mut self, teeth: Option<Teeth>) {
        self.teeth = teeth;
        self.worn();
    }

    /// Has its row hold it where its lip has worn back to.
    fn worn(&mut self) {
        let [a, b] = self.lip();
        self.cutter.move_to((a + b) * 0.5);
    }

    /// Its teeth, where it has some that wear.
    #[must_use]
    pub const fn teeth(&self) -> Option<&Teeth> {
        self.teeth.as_ref()
    }

    /// Puts a power harrow's `rotors` in its place: they stir the ground over its lip's width where it goes, and turn as they are told ([`Self::turn`]).
    #[must_use]
    pub fn that_stirs(mut self, rotors: Rotors) -> Self {
        self.stirs = Some(Stirs::new(rotors));
        self
    }

    /// Leaves its forces to something else: it breaks the ground where its lip goes, and levels it behind, and the ground does not hold it.
    pub(crate) const fn that_only_breaks(mut self) -> Self {
        self.blank = true;
        self
    }

    /// Puts its lip between `ends` (the body's frame) from now on.
    pub(crate) fn set_lip(&mut self, ends: [DVec3; 2]) {
        self.ends = ends;
        self.worn();
    }

    /// Tells its rotors how fast they turn over the coming step.
    pub const fn turn(&mut self, omega: RadiansPerSecond) {
        if let Some(s) = &mut self.stirs {
            s.omega = omega;
        }
    }

    /// What the ground takes from its rotors over the coming step, where it has some; nothing out of the ground.
    #[must_use]
    pub fn stirred(&self) -> Stirred {
        self.stirs.map_or_else(Stirred::default, |s| s.took)
    }

    /// Leaves its mouldboard rusted over `share` of it (0 to 1), as a wet month outside does; the soil it turns scours it
    /// bright again ([`super::board`]).
    pub fn rust(&mut self, share: f64) {
        self.board.rust = if share.is_finite() { share.clamp(0.0, 1.0) } else { 0.0 };
    }

    /// Scrapes its mouldboard clean of the soil stuck to it.
    pub const fn scrape(&mut self) {
        self.board.clogged = 0.0;
    }

    /// The shares of its mouldboard that are rust and that soil sticks to.
    #[must_use]
    pub const fn board(&self) -> [f64; 2] {
        [self.board.rust, self.board.clogged]
    }

    fn ends_now(&self, world: &World) -> Option<[DVec3; 2]> {
        let pose = world.pose(self.body)?;
        Some(self.lip().map(|p| pose.transform_point(p)))
    }

    /// Its lip's ends now, in the body's frame: a worn edge has gone back along its face by the depth it has lost, and so up too.
    fn lip(&self) -> [DVec3; 2] {
        let worn = self.teeth.map_or(0.0, |t| t.edge.worn().value());
        let (s, c) = (libm::sin(self.rake.value()), libm::cos(self.rake.value()));
        let back = (DVec3::Y * s - forward(self.ends) * c) * worn;
        self.ends.map(|p| p + back)
    }

    /// Phase 1: sets the tine's row for the coming step from the soil's failure load on it, and notes where its lip
    /// is. False where the world refused the row.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        if self.foreseen.is_none() {
            self.foresee(world, ground);
        }
        let found = self.foreseen.take().flatten();
        self.before = self.ends_now(world);
        let ahead = self.before.map_or(DVec3::X, forward);
        self.cutter.prepare(world, ahead, found.as_ref())
    }

    /// Works out what [`Self::prepare`] sets for the coming step without touching the world, so many tools can look at the ground at once. The next
    /// `prepare` sets it as it was found: neither the body nor the ground may move between the two.
    pub fn foresee(&mut self, world: &World, ground: &Ground) {
        if self.teeth.is_some() {
            self.worn();
        }
        self.foreseen = Some(if self.blank { None } else { self.force(world, ground) });
    }

    /// The failure load for the coming step as a cut (draft and vertical); `None` where the tine is still or out of
    /// the bank.
    pub(super) fn force(&mut self, world: &World, ground: &Ground) -> Option<Cut> {
        if let Some(s) = &mut self.stirs {
            s.took = Stirred::default();
        }
        let [a, b] = self.ends_now(world)?;
        let (v, w) = world.velocity(self.body)?;
        let pose = world.pose(self.body)?;
        let centre = pose.position;
        let mid = (a + b) * 0.5;
        let speed = (v + w.cross(mid - centre)).dot(forward([a, b]));
        if speed.is_nan() || (speed < -STILL && self.stirs.is_none()) {
            return None;
        }
        let tip = self.cutter.ahead(world)?;
        let cell = CellPos::under(Meters::new(tip.x), Meters::new(tip.z));
        let stood = ground.solid_units(cell) + self.stroke.removed(CellIndex { x: cell.x, z: cell.z });
        let depth = f64_of(stood) * UNIT.value() - tip.y;
        let g = world.settings().gravity.length();
        // What lies loose and how the bank is packed are read a cell on, where the tine has broken and laid none yet.
        let on = tip + forward([a, b]) * CELL.value();
        let on = CellPos::under(Meters::new(on.x), Meters::new(on.z));
        let heap = Heap::on(ground, on, tip.y, g);
        let state = ground.condition(cell);
        let in_bank = depth > 0.0;
        let (kind, depth, soil, density) = if in_bank {
            let kind = ground.kind_at(cell, whole(tip.y / UNIT.value())).unwrap_or(SoilKind::Loam);
            let soil = dug(ground, on, kind, Meters::new(depth));
            (kind, depth, soil, soil.bank_density.value())
        } else {
            let heap = heap.filter(|h| h.depth > 0.0)?;
            (heap.kind, heap.depth, heap.soil(), heap.density)
        };
        if depth.is_nan() {
            return None;
        }
        // Pitched nose down, its face stands steeper to the ground.
        let nose = (pose.rotation * forward(self.ends)).y.clamp(-1.0, 1.0);
        let tool = Tool {
            rake: Radians::new(self.rake.value() - libm::asin(nose)),
            depth: Meters::new(depth),
            slope: Radians::new(0.0),
            width: Meters::new((b - a).length()),
            crescents: true,
            unit_weight: PascalsPerMeter::new(density * g),
            cohesion: soil.cohesion,
            friction: soil.friction,
            tool_friction: soil.steel_friction,
            adhesion: soil.adhesion,
            surcharge: Pascals::new(heap.filter(|_| in_bank).map_or(0.0, |h| h.weight)),
            heaped: Newtons::new(0.0),
            density: KilogramsPerCubicMeter::new(density),
            speed: MetersPerSecond::new(speed.max(0.0)),
        };
        if let Some(s) = &mut self.stirs {
            return s.meets(&tool, kind);
        }
        let (draft, vertical) = match self.throw {
            Throw::InPlace => rip(&tool).map(|r| (r.draft, r.vertical))?,
            Throw::Turned { turn, board, .. } => {
                let driven = Meters::new(speed.max(0.0) * world.settings().step.value());
                let force = self.board.turns(tool, (turn, board), (kind, state.saturation), driven)?;
                (force.draft, force.vertical)
            }
        };
        let plane = cut(&tool).map_or(Radians::new(0.0), |c| c.plane);
        let mut found = Cut { plane, force: draft, draft, vertical };
        if let Some(teeth) = &mut self.teeth {
            found = teeth.bite((&tool, kind, 1.0), self.cutter.draft(world), world.settings().step, found);
        }
        (found.draft.value() > 0.0).then_some(found)
    }

    /// Phase 3: the lip's cuts, the cells it broke forgetting their load, the soil cut last step laid back, and what
    /// has lain long enough made ground.
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let mut out = self.rested(world.settings().step.value());
        out.extend(self.lay_back());
        if let (Some(from), Some(to)) = (self.before.take(), self.ends_now(world)) {
            self.goes_on((to[0] + to[1]) * 0.5);
            let flat = |p: DVec3| [Meters::new(p.x), Meters::new(p.z)];
            let depth = |at: CellIndex| {
                let cell = CellPos::new(at.x, at.z);
                ground.solid_units(cell) - whole(high(to, cell) / UNIT.value())
            };
            // What a clogged board pushes along stays in its furrow.
            let (shift, turned) = match self.throw {
                Throw::InPlace => (DVec3::ZERO, 1.0),
                Throw::Turned { side, .. } => {
                    ((to[1] - to[0]).normalize_or_zero() * side.value(), 1.0 - self.board.clogged)
                }
            };
            for (at, units) in self.stroke.sweep([flat(from[0]), flat(from[1])], [flat(to[0]), flat(to[1])], depth) {
                let cell = CellPos::new(at.x, at.z);
                out.push(Edit::Cut { cell, units });
                out.push(Edit::Loosen { cell });
                let c = centre(cell) + shift;
                let over = whole(f64_of(units) * turned).clamp(0, units.max(0));
                let laid = [(CellPos::under(Meters::new(c.x), Meters::new(c.z)), over), (cell, units - over)];
                self.from.extend(laid.into_iter().filter(|&(_, n)| n != 0));
            }
        }
        out.into_iter()
            .map(|edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            })
            .collect()
    }

    /// Notes that its lip is at `at`.
    fn goes_on(&mut self, at: DVec3) {
        if self.trail.last().is_none_or(|p| (at - *p).length() >= PACE) {
            self.trail.push(at);
            let old = self.trail.iter().take_while(|p| (at - **p).length() > TRAIL).count();
            self.trail.drain(..old);
        }
    }

    /// The height of the floor its lip cut nearest to `at`, within the metre behind it: what a landside's heel in its furrow runs on. None where it has
    /// been nowhere nearer than its own width.
    #[must_use]
    pub fn floor(&self, at: DVec3) -> Option<Meters> {
        let off = |p: &DVec3| libm::hypot(p.x - at.x, p.z - at.z);
        let nearest = self.trail.iter().min_by(|a, b| off(a).total_cmp(&off(b)))?;
        (off(nearest) < (self.ends[1] - self.ends[0]).length()).then_some(Meters::new(nearest.y))
    }

    /// A step of `dt` seconds passes over the soil laid down: the cells whose soil has lain for [`REST`] are ground.
    fn rested(&mut self, dt: f64) -> Vec<Edit> {
        let mut out = Vec::new();
        self.resting.retain_mut(|(cell, left)| {
            *left -= dt;
            let done = *left <= 0.0;
            if done {
                out.push(Edit::Till { cell: *cell });
            }
            !done
        });
        out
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
        for &(cell, _) in &from {
            let rest = if self.stirs.is_some() || self.blank { stir::LEVELLED } else { REST };
            match self.resting.binary_search_by_key(&cell, |(c, _)| *c) {
                Ok(at) => {
                    if let Some((_, left)) = self.resting.get_mut(at) {
                        *left = rest;
                    }
                }
                Err(at) => self.resting.insert(at, (cell, rest)),
            }
        }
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
        self.trail.clear();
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
