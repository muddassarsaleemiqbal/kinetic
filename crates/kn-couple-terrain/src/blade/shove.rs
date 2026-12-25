//! A blade through one step (`terrain.md` §4.2 B, §6.5).
//!
//! The pile ahead of the mouldboard is never held outside the terrain: it stays loose cells, so other machines can
//! drive on it and it spills past the blade's ends as windrows by the ground's own relaxation (§4.3). Each step the
//! loose soil on every cell whose centre the blade's foot swept over is shoved to a cell just ahead of the face, square
//! to it but for the face's friction ([`Face`], [`kn_terrain::Edit::Shift`]); bank the edge cuts is dropped there too, a step later.
//! The relaxation does not know the mouldboard is a wall, and a tall pile against it slumps both ways; so the soil on
//! the two cells behind the face, along its width, is shoved ahead too, as the mouldboard holds it in life (two cells:
//! a 60 Hz tick's two relaxation passes move soil at most a cell each; counted from the face's own cell, whose middle may
//! be half a cell behind it, and from where the face was, or a plough at 30 km/h leaves a trail of what slumped past it). A blade backing away shoves nothing, and a
//! raised one ([`Blade::raise`]) neither resists nor shoves. What lies loose under its edge the blade passes over: it
//! takes the top off a heap, as its operator does with one too big for his machine.
//!
//! A mouldboard holds its pile up to its top and no higher. What it shoves up on soil as high as that goes over it, and what it shoves up where the
//! pile's far side is steeper than it lies goes down that side ([`rolls`], `docs/decisions.md` §1257): the relaxation alone, two passes a tick, carries
//! soil off the face no faster than a slope far steeper than any soil's drives it, and stood a heap up as a spike against a blade at 1.2 m/s.
//!
//! The blade's resistance is one row capped at `kn_terrain_tool::blade`'s draft: Reece's cut at the edge, with the
//! loose soil over its wedge as surcharge, plus Coulomb's sliding friction of the pile on its base, `m g tan φ + c A`,
//! from the loose soil within reach of the face and above its edge. Its reach is two mouldboard heights: a pile against the
//! face no steeper than 26.6° stands within it, and loose soil's repose is steeper than that (§3.5), but for a slurry's.
//!
//! The edge may be tilted: each cell is cut to where the edge passes over it, and the bank holds the blade where along it that is
//! in it (`docs/decisions.md` §1596).
//!
//! The pile leans on the face, and one turned from its way rubs along it: a second row resists the blade along its own edge, up to `tan δ`
//! of what the first carried, or as much as brings the two together against its way where that is less (`docs/decisions.md` §903). So the
//! ground pushes a blade turned by `ψ` aside by `tan(ψ − δ)` of its draft, and one turned less than `δ` not at all.
//!
//! The pile's friction is its
//! repose angle, the angle at which loose soil slides on itself, and its cohesion none.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_terrain::{Commit, Edit, dug};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::{CellIndex, Cut, Stroke, Tool, blade, cut};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, Pascals, PascalsPerMeter, Radians,
};

use super::cast::Face;
use super::pile::{Laid, behind, drag, left, over, pile, pushed, rolls, swept};
use crate::climb::climbs;
use crate::cutter::{f64_of, forward, high, strips, whole};
use crate::{Cutter, Teeth};

/// Drawn back faster than this, m/s, the blade shoves nothing. One held still by what is before it is held on by it (`crate::bucket`).
const STILL: f64 = 1e-6;
/// Under this speed, m/s, soil has no way along the blade to speak of.
const CREEP: f64 = 1e-3;

/// What a blade shoves off a cell goes down its pile in layers no thicker than this, m, each where it comes to rest.
const LAYER: f64 = 0.25;

/// The loose soil on `cell` above `leave` m of it, shoved onto `to` ahead of a face whose top is `top` high, layer by layer from its own top
/// ([`rolls`]).
fn carried(
    ground: &Ground,
    (cell, leave): (CellPos, f64),
    (to, ahead, top): (CellPos, DVec3, f64),
    laid: &mut Laid,
) -> Vec<Edit> {
    let deep = ground.surface(cell) - f64_of(ground.solid_units(cell)) * UNIT.value() - leave;
    let layers = (1u32..16).find(|n| f64::from(*n) * LAYER >= deep).unwrap_or(16);
    let each = (deep / f64::from(layers)).max(0.0);
    let layer = |k: u32| {
        let to = rolls(ground, to, (ahead, top), laid, each);
        Edit::Shift { cell, leave: Meters::new(leave + f64::from(k) * each), to }
    };
    (0..layers).rev().map(layer).collect()
}

/// An edge in the bank: how deep it is where it is in it, m, and over what share of its width, 0 to 1; about where along it that is, and that place, world.
/// Out of it altogether, its middle, and how far over the bank that passes, m, counted down.
struct Bite {
    depth: f64,
    share: f64,
    place: f64,
    edge: DVec3,
}

/// A blade on a body.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Blade {
    id: u32,
    body: BodyId,
    cutter: Cutter,
    /// The row the soil's rubbing along the face resists it with, and that force over the first row's for the coming step.
    rub: ExternalRowId,
    rubs: f64,
    stroke: Stroke,
    /// The edge's two ends, in the body's frame.
    ends: [DVec3; 2],
    /// The mouldboard's height.
    height: f64,
    /// The rake of its face at the edge.
    rake: Radians,
    /// The edge's ends (world) when the step began.
    before: Option<[DVec3; 2]>,
    /// Bank the edge cut, to drop ahead of the face.
    cut: Ledger,
    /// The pile's push found for the coming step, N.
    push: f64,
    sub: u32,
    /// How far along the edge the soil it shoved fell short of its way, m ([`Face::shoves`]).
    #[serde(default)]
    owed: f64,
    /// The draft the edge alone was set for the last step, as a share of the blade's: what of the row wears it.
    #[serde(default)]
    share: f64,
    /// Its teeth, where they wear.
    #[serde(default)]
    teeth: Option<Teeth>,
    /// Its force for the coming step, where it has looked ahead ([`Self::foresee`]) and not set it yet: never at the end of a step, so no save has it.
    #[serde(skip)]
    foreseen: Option<Option<Cut>>,
}

impl Blade {
    /// A blade on `body`, numbered `id` in the terrain's commits: its edge from `ends[0]` to `ends[1]` (the body's
    /// frame), its face at `rake` at the edge, its mouldboard `height` tall.
    ///
    /// # Errors
    ///
    /// As [`Cutter::new`]'s.
    pub fn new(
        world: &mut World,
        (body, id): (BodyId, u32),
        ends: [DVec3; 2],
        rake: Radians,
        height: Meters,
    ) -> Result<Self, JointError> {
        let cutter = Cutter::new(world, body, (ends[0] + ends[1]) * 0.5, forward(ends))?;
        let point = world.pose(body).ok_or(JointError::NoSuchBody)?.transform_point((ends[0] + ends[1]) * 0.5);
        let side = RowSide::Body { body, force: DVec3::Z, point, moment: DVec3::ZERO };
        let rub = world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })?;
        Ok(Self {
            id,
            body,
            cutter,
            rub,
            rubs: 0.0,
            stroke: Stroke::new(CELL),
            ends,
            height: height.value(),
            rake,
            before: None,
            cut: Ledger::default(),
            push: 0.0,
            sub: 0,
            owed: 0.0,
            share: 0.0,
            teeth: None,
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

    /// The pile's push set for the coming step: Coulomb's sliding friction on its base.
    #[must_use]
    pub const fn push(&self) -> f64 {
        self.push
    }

    /// Bank the edge cut that is still to be dropped ahead of it.
    #[must_use]
    pub const fn held(&self) -> &Ledger {
        &self.cut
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

    fn ends_now(&self, world: &World) -> Option<[DVec3; 2]> {
        let pose = world.pose(self.body)?;
        Some([pose.transform_point(self.ends[0]), pose.transform_point(self.ends[1])])
    }

    /// Phase 1: sets the blade's rows for the coming step from the edge's cut and the pile within reach, and notes
    /// where the edge is. False where the world refused the row.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        let found = match self.foreseen.take() {
            Some(found) => found,
            None => self.force(world, ground),
        };
        self.before = self.ends_now(world);
        let ahead = self.before.map_or(DVec3::X, forward);
        self.rub(world) && self.cutter.prepare(world, ahead, found.as_ref())
    }

    /// Works out what [`Self::prepare`] sets for the coming step without touching the world, so it can look at the ground beside a machine's tracks.
    /// The next `prepare` sets it as it was found: neither the body nor the ground may move between the two.
    pub fn foresee(&mut self, world: &World, ground: &Ground) {
        self.foreseen = Some(self.force(world, ground));
    }

    /// Sets the row along the edge for the coming step, by what the other carried over the last one.
    fn rub(&self, world: &mut World) -> bool {
        let Some([a, b]) = self.ends_now(world) else { return false };
        let cap = self.rubs * self.cutter.draft(world).value().max(0.0);
        let force = (b - a).normalize_or(DVec3::Z);
        let side = RowSide::Body { body: self.body, force, point: (a + b) * 0.5, moment: DVec3::ZERO };
        world.set_external_row_sides(self.rub, &[side])
            && world.set_external_row(self.rub, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 })
    }

    /// How its edge at `[a, b]` stands in the bank, as that stood before this pass: the edge lowers its own cell as it crosses it (`terrain.md`
    /// §9 risk 3).
    fn bites(&self, ground: &Ground, [a, b]: [DVec3; 2]) -> Bite {
        let look = |place: f64| {
            let edge = a + (b - a) * place;
            let cell = CellPos::under(Meters::new(edge.x), Meters::new(edge.z));
            let stood = ground.solid_units(cell) + self.stroke.removed(CellIndex { x: cell.x, z: cell.z });
            (f64_of(stood) * UNIT.value() - edge.y, edge)
        };
        let (mut all, mut met, mut deep, mut turn) = (0.0, 0.0, 0.0, 0.0);
        for place in strips((b - a).length()) {
            let (depth, _) = look(place);
            all += 1.0;
            if depth > 0.0 {
                (met, deep, turn) = (met + 1.0, deep + depth, turn + depth * place);
            }
        }
        let (depth, edge) = look(0.5);
        if deep <= 0.0 {
            return Bite { depth: depth.min(0.0), share: 1.0, place: 0.5, edge };
        }
        let place = turn / deep;
        Bite { depth: deep / met, share: met / all, place, edge: look(place).1 }
    }

    /// The blade's force for the coming step as a cut (draft and vertical); `None` where it is still or meets
    /// nothing.
    fn force(&mut self, world: &World, ground: &Ground) -> Option<Cut> {
        (self.push, self.rubs) = (0.0, 0.0);
        let [a, b] = self.ends_now(world)?;
        let (v, w) = world.velocity(self.body)?;
        let centre = world.pose(self.body)?.position;
        let mid = (a + b) * 0.5;
        let ahead = forward([a, b]);
        let went = v + w.cross(mid - centre);
        let speed = went.dot(ahead);
        if speed.is_nan() || speed < -STILL {
            return None;
        }
        let g = world.settings().gravity.length();
        let (pile, face) = pile(ground, [a, b], 2.0 * self.height);
        let on = went * (0.5 * world.settings().step.value());
        let bite = self.bites(ground, [a + on, b + on]);
        let (edge, depth) = (bite.edge, bite.depth);
        let cell = CellPos::under(Meters::new(edge.x), Meters::new(edge.z));
        // Over the ground, it is the snow lying on it that the edge cuts.
        let cover = ground.snow(cell);
        let covered = depth <= 0.0 && depth + cover.depth().value() > 0.0;
        let depth = if covered { depth + cover.depth().value() } else { depth };
        let under = ground.kind_at(cell, whole(edge.y / UNIT.value())).unwrap_or(SoilKind::Loam);
        let kind = if covered { SoilKind::Snow } else { under };
        // How it is packed is read a cell on, which the edge has not been in yet.
        let on = edge + ahead * CELL.value();
        let on = CellPos::under(Meters::new(on.x), Meters::new(on.z));
        let soil = if covered { *kind.params() } else { dug(ground, on, kind, Meters::new(depth)) };
        let density = if covered { cover.density().value() } else { soil.bank_density.value() };
        let surcharge = if pile.base.value() > 0.0 { pile.mass.value() * g / pile.base.value() } else { 0.0 };
        let bank = |c: CellPos| {
            f64_of(ground.solid_units(c)) * UNIT.value() + if covered { ground.snow(c).depth().value() } else { 0.0 }
        };
        let tool = Tool {
            rake: self.rake,
            depth: Meters::new(depth.max(0.0)),
            slope: climbs((edge, ahead), (edge.y + depth, depth), soil.friction, bank),
            width: Meters::new((b - a).length() * bite.share),
            crescents: true,
            unit_weight: PascalsPerMeter::new(density * g),
            cohesion: soil.cohesion,
            friction: soil.friction,
            tool_friction: soil.steel_friction,
            adhesion: soil.adhesion,
            surcharge: Pascals::new(surcharge),
            heaped: Newtons::new(0.0),
            density: KilogramsPerCubicMeter::new(density),
            speed: MetersPerSecond::new(speed),
        };
        let gravity = MetersPerSecondSquared::new(g);
        let found = if depth > 0.0 { blade(&tool, &pile, gravity) } else { None };
        let (draft, vertical, push) = match found {
            Some(f) => (f.draft.value(), f.vertical.value(), f.push.value()),
            None => {
                let push = (pile.mass.value() * g * libm::tan(pile.friction.value())).max(0.0);
                (push, -face * push, push)
            }
        };
        self.push = push;
        // The bank holds it where it is in it, and the pile over its whole width.
        let place = if draft > 0.0 { bite.place + (0.5 - bite.place) * (push / draft).min(1.0) } else { 0.5 };
        self.cutter.hold_at(self.ends[0] + (self.ends[1] - self.ends[0]) * place);
        let along = went.dot((b - a).normalize_or_zero()).abs() / speed.max(CREEP);
        let leans = if draft > 0.0 { push / draft } else { 0.0 };
        self.rubs = along.min(leans * face + (1.0 - leans) * libm::tan(tool.tool_friction.value()));
        let plane = cut(&tool).map_or(Radians::new(0.0), |c| c.plane);
        let mut found =
            Cut { plane, force: Newtons::new(draft), draft: Newtons::new(draft), vertical: Newtons::new(vertical) };
        // The pile leans on the mouldboard: only the rest of what the blade is held with wears its edge.
        let worn = Newtons::new(self.cutter.draft(world).value() * self.share);
        if let Some(teeth) = &mut self.teeth {
            found = teeth.bite((&tool, kind, 1.0), worn, world.settings().step, found);
        }
        let draft = found.draft.value();
        self.share = if draft > 0.0 { 1.0 - push / draft } else { 0.0 };
        (draft > 0.0).then_some(found)
    }

    /// Phase 3: the edge's cuts, the pile shoved ahead of the face, and the bank cut last step dropped there.
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let (Some(from), Some(to)) = (self.before.take(), self.ends_now(world)) else { return Vec::new() };
        let mut out = Vec::new();
        let flat = |p: DVec3| [Meters::new(p.x), Meters::new(p.z)];
        // Tilted, it goes deeper at one end than at the other.
        let depth = |at: CellIndex| {
            let cell = CellPos::new(at.x, at.z);
            ground.solid_units(cell) - whole(high(to, cell) / UNIT.value())
        };
        for (at, units) in self.stroke.sweep([flat(from[0]), flat(from[1])], [flat(to[0]), flat(to[1])], depth) {
            out.push(Edit::Cut { cell: CellPos::new(at.x, at.z), units });
        }
        // Backing away, the face leaves its pile where it stands.
        let face = Face::new(from, to);
        let advanced = face.advance > 0.0;
        let mut shoved = if advanced { swept(from, to) } else { Vec::new() };
        for cell in if advanced { behind(to, 2.5 * CELL.value() + face.advance) } else { Vec::new() } {
            if let Err(at) = shoved.binary_search_by_key(&(cell.z, cell.x), |c| (c.z, c.x)) {
                shoved.insert(at, cell);
            }
        }
        let top = 0.5 * (to[0].y + to[1].y) + self.height;
        let mut laid = Laid::new();
        for cell in shoved {
            // The cover goes first: a pile stands on it, and is shoved on after.
            let ends = to;
            let leave = Meters::new(over(ground, ends, cell).max(0.0));
            let cleared = ground.snow(cell).depth().value() > leave.value();
            let (loose, share) = pushed(ground, ends, cell);
            if !cleared && share <= 0.0 {
                continue;
            }
            let to = face.shoves(cell, drag(loose), &mut self.owed);
            if cleared {
                out.push(Edit::Clear { cell, leave, to });
            }
            if share > 0.0 {
                out.extend(carried(ground, (cell, left(ground, ends, cell)), (to, face.ahead, top), &mut laid));
            }
        }
        out.extend(self.drop_cut(ground, to, &face, &mut laid));
        out.into_iter()
            .map(|edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            })
            .collect()
    }

    /// The bank the edge cut, dropped in equal shares on the cells just ahead of the face along its width.
    fn drop_cut(&mut self, ground: &Ground, to: [DVec3; 2], face: &Face, laid: &mut Laid) -> Vec<Edit> {
        let mut out = Vec::new();
        if self.cut.total() == 0 {
            return out;
        }
        let mut cells: Vec<CellPos> = Vec::new();
        let top = 0.5 * (to[0].y + to[1].y) + self.height;
        let n = (1u32..).take(4096).find(|&k| f64::from(k) * CELL.value() >= (to[1] - to[0]).length()).unwrap_or(1);
        for k in 0..n {
            let p = to[0] + (to[1] - to[0]) * ((f64::from(k) + 0.5) / f64::from(n));
            let c = rolls(ground, face.front(p), (face.ahead, top), laid, 0.0);
            if cells.last() != Some(&c) {
                cells.push(c);
            }
        }
        let mut left = u64::try_from(cells.len()).unwrap_or(1);
        for cell in cells {
            let part = self.cut.take(self.cut.total() / left.max(1));
            left = left.saturating_sub(1);
            for kind in SoilKind::ALL {
                let mut ticks = part.ticks(kind);
                while ticks > 0 {
                    let n = u32::try_from(ticks).unwrap_or(u32::MAX);
                    ticks -= u64::from(n);
                    out.push(Edit::Deposit { cell, kind, ticks: n });
                }
            }
        }
        out
    }

    /// Raises the blade clear of the ground for the coming step: its row resists nothing and it shoves nothing.
    /// False where the world refused the row.
    pub fn raise(&mut self, world: &mut World) -> bool {
        self.before = None;
        (self.push, self.rubs) = (0.0, 0.0);
        let ahead = self.ends_now(world).map_or(DVec3::X, forward);
        self.rub(world) && self.cutter.prepare(world, ahead, None)
    }

    /// Phase 4: takes in `soil` the terrain cut for this blade, to drop ahead of it next step.
    pub fn fill(&mut self, soil: &mut Ledger) -> bool {
        self.cut.absorb(soil)
    }
}
