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
//! raised one ([`Blade::raise`]) neither resists nor shoves.
//!
//! The blade's resistance is one row capped at `kn_terrain_tool::blade`'s draft: Reece's cut at the edge, with the
//! loose soil over its wedge as surcharge, plus Coulomb's sliding friction of the pile on its base, `m g tan φ + c A`,
//! from the loose soil within reach of the face. Its reach is two mouldboard heights: a pile against the face no
//! steeper than 26.6° stands within it, and loose soil's repose is steeper than that (§3.5), but for a slurry's. The pile's friction is its
//! repose angle, the angle at which loose soil slides on itself, and its cohesion none.

use kn_math::DVec3;
use kn_physics::{BodyId, JointError, World};
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind, TICK};
use kn_terrain_tool::{CellIndex, Cut, Pile, Stroke, Tool, blade, cut};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{
    Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, Pascals,
    PascalsPerMeter, Radians, SquareMeters,
};

use super::cast::Face;
use crate::cutter::{centre, f64_of, forward, whole};
use crate::{Cutter, Teeth};

/// Below this speed the blade is taken as still.
const STILL: f64 = 1e-6;

/// A blade on a body.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Blade {
    id: u32,
    body: BodyId,
    cutter: Cutter,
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
        Ok(Self {
            id,
            body,
            cutter,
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

    /// Phase 1: sets the blade's row for the coming step from the edge's cut and the pile within reach, and notes
    /// where the edge is. False where the world refused the row.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        let found = self.force(world, ground);
        self.before = self.ends_now(world);
        let ahead = self.before.map_or(DVec3::X, forward);
        self.cutter.prepare(world, ahead, found.as_ref())
    }

    /// The blade's force for the coming step as a cut (draft and vertical); `None` where it is still or meets
    /// nothing.
    fn force(&mut self, world: &World, ground: &Ground) -> Option<Cut> {
        self.push = 0.0;
        let [a, b] = self.ends_now(world)?;
        let (v, w) = world.velocity(self.body)?;
        let centre = world.pose(self.body)?.position;
        let mid = (a + b) * 0.5;
        let ahead = forward([a, b]);
        let speed = (v + w.cross(mid - centre)).dot(ahead);
        if speed.is_nan() || speed < STILL {
            return None;
        }
        let g = world.settings().gravity.length();
        let pile = pile(ground, [a, b], 2.0 * self.height, g);
        let edge = self.cutter.ahead(world)?;
        let cell = CellPos::under(Meters::new(edge.x), Meters::new(edge.z));
        // The bank as it stood before this pass: the edge lowers its own cell as it crosses it (`terrain.md` §9 risk 3).
        let stood = ground.solid_units(cell) + self.stroke.removed(CellIndex { x: cell.x, z: cell.z });
        let depth = f64_of(stood) * UNIT.value() - edge.y;
        // Over the ground, it is the snow lying on it that the edge cuts.
        let cover = ground.snow(cell);
        let covered = depth <= 0.0 && depth + cover.depth().value() > 0.0;
        let depth = if covered { depth + cover.depth().value() } else { depth };
        let under = ground.kind_at(cell, whole(edge.y / UNIT.value())).unwrap_or(SoilKind::Loam);
        let kind = if covered { SoilKind::Snow } else { under };
        let soil = if covered { *kind.params() } else { ground.condition(cell).soil(kind, Meters::new(depth)) };
        let density = if covered { cover.density().value() } else { soil.bank_density.value() };
        let surcharge = if pile.base.value() > 0.0 { pile.mass.value() * g / pile.base.value() } else { 0.0 };
        let tool = Tool {
            rake: self.rake,
            depth: Meters::new(depth.max(0.0)),
            width: Meters::new((b - a).length()),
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
                (push, -libm::tan(tool.tool_friction.value()) * push, push)
            }
        };
        self.push = push;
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
        let edge = whole(0.5 * (to[0].y + to[1].y) / UNIT.value());
        let depth = |at: CellIndex| ground.solid_units(CellPos::new(at.x, at.z)) - edge;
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
        for cell in shoved {
            // The cover goes first: a pile stands on it, and is shoved on after.
            let under = f64_of(ground.solid_units(cell)) * UNIT.value();
            let leave = Meters::new(((to[0].y + to[1].y) * 0.5 - under).max(0.0));
            let cleared = ground.snow(cell).depth().value() > leave.value();
            let loose = ground.loose_ticks(cell);
            if !cleared && loose.iter().all(|&n| n == 0) {
                continue;
            }
            let to = face.shoves(cell, drag(loose), &mut self.owed);
            if cleared {
                out.push(Edit::Clear { cell, leave, to });
            }
            if loose.iter().any(|&n| n > 0) {
                out.push(Edit::Shift { cell, to });
            }
        }
        out.extend(self.drop_cut(to, &face));
        out.into_iter()
            .map(|edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            })
            .collect()
    }

    /// The bank the edge cut, dropped in equal shares on the cells just ahead of the face along its width.
    fn drop_cut(&mut self, to: [DVec3; 2], face: &Face) -> Vec<Edit> {
        let mut out = Vec::new();
        if self.cut.total() == 0 {
            return out;
        }
        let mut cells: Vec<CellPos> = Vec::new();
        let n = (1u32..).take(4096).find(|&k| f64::from(k) * CELL.value() >= (to[1] - to[0]).length()).unwrap_or(1);
        for k in 0..n {
            let p = to[0] + (to[1] - to[0]) * ((f64::from(k) + 0.5) / f64::from(n));
            let c = face.front(p);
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
        self.push = 0.0;
        let ahead = self.ends_now(world).map_or(DVec3::X, forward);
        self.cutter.prepare(world, ahead, None)
    }

    /// Phase 4: takes in `soil` the terrain cut for this blade, to drop ahead of it next step.
    pub fn fill(&mut self, soil: &mut Ledger) -> bool {
        self.cut.absorb(soil)
    }
}

/// The friction of `loose` soil on the face, `tan δ`, by its kinds' shares: snow's where there is none.
fn drag(loose: [u32; 8]) -> f64 {
    let all: f64 = loose.iter().map(|&n| f64::from(n)).sum();
    let tan = |kind: SoilKind| libm::tan(kind.params().steel_friction.value());
    if all > 0.0 {
        SoilKind::ALL.into_iter().zip(loose).map(|(kind, n)| tan(kind) * f64::from(n) / all).sum()
    } else {
        tan(SoilKind::Snow)
    }
}

/// The loose soil within `reach` ahead of an edge from `a` to `b`, along its width: its mass, base, and repose angle
/// as its friction (mass-weighted on the tangent), with no cohesion.
fn pile(ground: &Ground, [a, b]: [DVec3; 2], reach: f64, _g: f64) -> Pile {
    let ahead = forward([a, b]);
    let along = (b - a).normalize_or_zero();
    let width = (b - a).length();
    let mid = (a + b) * 0.5;
    let corners = [a, b, b + ahead * reach, a + ahead * reach];
    let (lo, hi) = corners
        .iter()
        .fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(l, h), p| (l.min(*p), h.max(*p)));
    let (x0, z0) = (
        CellPos::under(Meters::new(lo.x), Meters::new(lo.z)).x,
        CellPos::under(Meters::new(lo.x), Meters::new(lo.z)).z,
    );
    let hi_cell = CellPos::under(Meters::new(hi.x), Meters::new(hi.z));
    let (mut ticks, mut cells, mut tan_sum) = (0u64, 0u32, 0.0);
    for z in z0..=hi_cell.z {
        for x in x0..=hi_cell.x {
            let cell = CellPos::new(x, z);
            let p = centre(cell) - mid;
            let (s, t) = (p.dot(ahead), p.dot(along));
            if s <= 0.0 || s > reach || t.abs() > 0.5 * width {
                continue;
            }
            cells += 1;
            let deep = ground.loose_deep(cell);
            for (kind, n) in SoilKind::ALL.into_iter().zip(ground.loose_ticks(cell)) {
                ticks += u64::from(n);
                tan_sum += f64::from(n) * libm::tan(ground.lies(cell, kind, deep).value());
            }
        }
    }
    let mass = TICK.value() * f64_of(i64::try_from(ticks).unwrap_or(i64::MAX));
    let tan = if ticks > 0 { tan_sum / f64_of(i64::try_from(ticks).unwrap_or(i64::MAX)) } else { 0.0 };
    Pile {
        mass: Kilograms::new(mass),
        base: SquareMeters::new(f64::from(cells) * CELL.value() * CELL.value()),
        friction: Radians::new(libm::atan(tan)),
        cohesion: Pascals::new(0.0),
    }
}

/// The cells whose centres lie in the quad an edge swept from `from` to `to`, in cell order.
fn swept(from: [DVec3; 2], to: [DVec3; 2]) -> Vec<CellPos> {
    let quad = [from[0], from[1], to[1], to[0]].map(|p| [p.x, p.z]);
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &quad {
        lo = [lo[0].min(p[0]), lo[1].min(p[1])];
        hi = [hi[0].max(p[0]), hi[1].max(p[1])];
    }
    let (a, b) = (
        CellPos::under(Meters::new(lo[0]), Meters::new(lo[1])),
        CellPos::under(Meters::new(hi[0]), Meters::new(hi[1])),
    );
    let mut out = Vec::new();
    for z in a.z..=b.z {
        for x in a.x..=b.x {
            let cell = CellPos::new(x, z);
            let c = centre(cell);
            if inside(&quad, [c.x, c.z]) {
                out.push(cell);
            }
        }
    }
    out
}

/// The cells whose centres lie within `depth` behind an edge at `ends` and along its width, in cell order.
fn behind(ends: [DVec3; 2], depth: f64) -> Vec<CellPos> {
    let back = -forward(ends) * depth;
    swept([ends[0] + back, ends[1] + back], ends)
}

/// Whether `p` is inside the convex quad `q` (either winding), its edges counted in.
fn inside(q: &[[f64; 2]; 4], p: [f64; 2]) -> bool {
    let mut sign = 0.0;
    for i in 0..4 {
        let (Some(a), Some(b)) = (q.get(i), q.get((i + 1) % 4)) else { return false };
        let cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
        if cross != 0.0 {
            if sign != 0.0 && cross.signum() != sign {
                return false;
            }
            sign = cross.signum();
        }
    }
    sign != 0.0
}
