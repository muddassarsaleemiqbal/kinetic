//! A bucket is dragged through the bank and shears it all the way. A shovel is not: it goes in along its own face, edge
//! first, shearing nothing, and the soil on it breaks out only when it is levered up. So the ground holds the blade four
//! ways, each a row in the solve with the most the soil can carry:
//!
//! - **the edge** going in: Terzaghi's bearing capacity at its depth on a strip as wide as the blade is thick;
//! - **both faces' skin**, in and out: the soil's adhesion and the friction of its pressure at rest,
//!   `2 w l (c_a + K₀ σ tan δ)` over the length `l` in the ground, `K₀ = 1 − sin φ` (Jaky, 1944, as Das, *Principles of
//!   Foundation Engineering*, 7th ed., 2010, §7.2). A shovel pushed in stands there by itself;
//! - **the soil in front**, as the face is raised against it: Reece and McKyes's passive wedge for a blade at its rake and
//!   depth with soil failing round both ends ([`kn_terrain_tool::cut`]), a third of the way up what is in the ground, as a
//!   pressure that grows with depth has it. Once the face has gone a few hundredths of its depth against it the wedge has broken
//!   out: its cohesion is gone, and its weight and friction are left ([`Bite`]);
//! - **the bank behind**, as the shaft is pulled down: the back's upper half bears on it like a footing. It is the lever's
//!   fulcrum, and where the ground is too soft it gives.
//!
//! Sideways and against a turn it is held by the same: its faces' skin drags whichever way they slide, and turned about its shaft it leans with one half on the bank ahead and the other on the
//! bank behind. So a shovel pushed in stands there with nobody's hand on it.
//!
//! What the edge sweeps comes out of the bank as a bucket's cut does and rides on the blade: a shovelful is what the cut
//! took. More than a heaped blade holds falls off once the blade is out.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_terrain::{Commit, dug};
use kn_terrain_soil::{Footing, Ledger, SoilParams, capacity};
use kn_terrain_tool::{Tool, cut, heaped_volume};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{CubicMeters, Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians};

use crate::Load;
use crate::cutter::{forward, share, whole};
use crate::scoop::Scoop;

/// A shovel's blade: how long it is from its edge to its tread, how deep its dish, and how thick its edge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ShovelBlade {
    /// From the edge to the tread.
    pub length: Meters,
    /// How deep the dish is.
    pub dish: Meters,
    /// The edge's thickness.
    pub edge: Meters,
}

/// The most the ground can hold the blade with where it stands, N.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hold {
    /// The edge going in.
    pub edge: f64,
    /// Both faces' skin.
    pub skin: f64,
    /// The soil on the face, broken out.
    pub front: f64,
    /// The bank behind, bearing.
    pub back: f64,
}

/// How far soil is pushed for its whole passive push, over how deep it is: 0.05 for a compacted lean clay, 0.02 for a silt (Clough, 1991, as Caltrans,
/// *Trenching and Shoring Manual*, 2025, table 4-1, has it). Twice as far on, its cohesion is gone (an estimate).
const BREAKS: f64 = 0.05;
const BROKEN: f64 = 0.1;

/// How far the soil on the face has been pushed since the blade went in to where it is, m, and how deep that is (`docs/decisions.md` §1270).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Bite {
    pushed: f64,
    deep: f64,
}

impl Bite {
    /// Moved on by `by` m out of the face with the lip `depth` m deep: what is deeper than it was is whole.
    fn goes(&mut self, by: f64, depth: f64) {
        if depth > self.deep {
            self.pushed *= self.deep / depth;
            self.deep = depth;
        }
        self.pushed += by.max(0.0);
    }

    /// The share of the soil's cohesion that is left.
    fn whole(&self) -> f64 {
        let over = if self.deep > 0.0 { self.pushed / self.deep } else { 0.0 };
        ((BROKEN - over) / (BROKEN - BREAKS)).clamp(0.0, 1.0)
    }
}

/// Where the blade is in the ground, world.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Lie {
    lip: DVec3,
    /// Up the blade from the edge, and out of its face.
    up: DVec3,
    out: DVec3,
    /// The length of it in the ground, and how deep its lip is, m.
    buried: f64,
    deep: f64,
    hold: Hold,
}

/// A shovel on a body: the body's `+y` out of the blade's face, its lip from `ends[0]` to `ends[1]`, `+y × (ends[1] −
/// ends[0])` the way it goes in.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shovel {
    scoop: Scoop,
    blade: ShovelBlade,
    /// The edge's, the skin's, the front's and the back's rows.
    rows: [ExternalRowId; 4],
    /// What holds it sideways, against a turn about its shaft and against one over its side.
    #[serde(default)]
    stands: Option<[ExternalRowId; 3]>,
    hold: Hold,
    #[serde(default)]
    bite: Bite,
}

impl Shovel {
    /// A shovel on `body`, numbered `id` in the terrain's commits, its lip's ends in the body's frame.
    ///
    /// # Errors
    ///
    /// [`JointError::NoSuchBody`] for a body not in this world, or a blade with no area; otherwise as
    /// [`World::add_external_row`]'s.
    pub fn new(
        world: &mut World,
        (body, id): (BodyId, u32),
        ends: [DVec3; 2],
        blade: ShovelBlade,
    ) -> Result<Self, JointError> {
        let point = world.pose(body).ok_or(JointError::NoSuchBody)?.position;
        let width = Meters::new((ends[1] - ends[0]).length());
        let middle = (ends[0] + ends[1]) * 0.5 - forward(ends) * (0.5 * blade.length.value());
        let load = Load::new(body, middle, blade.length, width).ok_or(JointError::NoSuchBody)?;
        let side = RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO };
        let mut row = |kind| world.add_external_row(&[side], kind);
        let none = ExternalKind::Resist { cap: 0.0, rate: 0.0 };
        let rows =
            [row(none)?, row(ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })?, row(none)?, row(none)?];
        let loose = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let stands = Some([row(loose)?, row(loose)?, row(loose)?]);
        Ok(Self {
            scoop: Scoop::new(id, load, ends),
            blade,
            rows,
            stands,
            hold: Hold::default(),
            bite: Bite::default(),
        })
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.scoop.id
    }

    /// The soil on it.
    #[must_use]
    pub const fn load(&self) -> &Load {
        &self.scoop.load
    }

    /// The most the ground could hold it with over the last step.
    #[must_use]
    pub const fn hold(&self) -> Hold {
        self.hold
    }

    /// The loose soil a heaped blade holds: its dish, and ISO 7451's heap over it.
    #[must_use]
    pub fn heaped(&self) -> CubicMeters {
        let (w, l) = (self.width(), self.blade.length);
        heaped_volume(CubicMeters::new(w.value() * l.value() * self.blade.dish.value()), w, l)
    }

    fn width(&self) -> Meters {
        Meters::new((self.scoop.ends[1] - self.scoop.ends[0]).length())
    }

    /// Phase 1: sets its rows from the ground it stands in, and notes where the lip is. False where the world refused one.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        let lie = self.lie(world, ground);
        self.pushes(world, lie.as_ref());
        self.scoop.note(world);
        self.hold = lie.map_or_else(Hold::default, |l| l.hold);
        let Hold { edge, skin, front, back } = self.hold;
        let resist = |cap| ExternalKind::Resist { cap, rate: 0.0 };
        let kinds =
            [resist(edge), ExternalKind::Bounded { cap: skin, slope: 0.0, rate: 0.0 }, resist(front), resist(back)];
        let along = lie.map(|l| {
            let at = |part: f64| l.lip + l.up * (part * l.buried);
            [(l.up, l.lip), (l.up, at(0.5)), (-l.out, at(1.0 / 3.0)), (l.out, at(0.75))]
        });
        let body = self.scoop.load.body();
        let mut ok = true;
        for (i, (&row, kind)) in self.rows.iter().zip(kinds).enumerate() {
            if let Some(&(force, point)) = along.as_ref().and_then(|a| a.get(i)) {
                let side = RowSide::Body { body, force, point, moment: DVec3::ZERO };
                ok &= world.set_external_row_sides(row, &[side]);
            }
            ok &= world.set_external_row(row, kind);
        }
        ok && self.stand(world, lie.as_ref())
    }

    /// Moves on how far the soil on the face has been pushed, a third of the way up what is in the ground.
    fn pushes(&mut self, world: &World, lie: Option<&Lie>) {
        let body = self.scoop.load.body();
        let (Some(l), Some(pose), Some((v, w))) = (lie, world.pose(body), world.velocity(body)) else {
            self.bite = Bite::default();
            return;
        };
        let at = l.lip + l.up * (l.buried / 3.0);
        let by = (v + w.cross(at - pose.position)).dot(l.out) * world.settings().step.value();
        self.bite.goes(by, l.deep);
    }

    /// Sets what holds it sideways and against turning.
    fn stand(&self, world: &mut World, lie: Option<&Lie>) -> bool {
        let Some([aside, about, over]) = self.stands else { return true };
        let (body, wide) = (self.scoop.load.body(), self.width().value());
        let mut set = |row, (force, moment, point), cap| {
            let sides = [RowSide::Body { body, force, point, moment }];
            let held = ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 };
            (cap == 0.0 || world.set_external_row_sides(row, &sides)) && world.set_external_row(row, held)
        };
        let Some(l) = lie else {
            let none = (DVec3::ZERO, DVec3::Y, DVec3::ZERO);
            return [aside, about, over].into_iter().all(|row| set(row, none, 0.0));
        };
        let at = l.lip + l.up * (0.5 * l.buried);
        let Hold { skin, front, back, .. } = l.hold;
        // The skin's drag on a rectangle turned in its own plane is that of a quarter of its diagonal, within a tenth.
        let spins = 0.25 * skin * libm::hypot(wide, l.buried);
        // Each half of the face at half its strength, a half of the width apart; and its edges.
        let turns = 0.25 * wide * front.min(back) + 0.25 * wide * skin;
        set(aside, (l.up.cross(l.out), DVec3::ZERO, at), skin)
            && set(about, (DVec3::ZERO, l.up, at), turns)
            && set(over, (DVec3::ZERO, l.out, at), spins)
    }

    /// Where it lies in the ground and what holds it; `None` for a lip out of the bank.
    fn lie(&self, world: &World, ground: &Ground) -> Option<Lie> {
        let turn = world.pose(self.scoop.load.body())?.rotation;
        let (lip, speed) = self.scoop.lip(world)?;
        let (up, out) = (turn * -forward(self.scoop.ends), turn * DVec3::Y);
        let cell = |p: DVec3| CellPos::under(Meters::new(p.x), Meters::new(p.z));
        let depth = self.scoop.stood(ground, cell(lip)) - lip.y;
        if depth.is_nan() || depth <= 0.0 {
            return None;
        }
        // Flat or pointing down, all of it is under.
        let buried = if up.y * self.blade.length.value() > depth { depth / up.y } else { self.blade.length.value() };
        let kind = ground.kind_at(cell(lip), whole(lip.y / UNIT.value()))?;
        let soil = &dug(ground, cell(lip), kind, Meters::new(depth));
        let gravity = world.settings().gravity.length();
        let hold = Hold {
            edge: self.edge(soil, gravity, depth),
            skin: self.skin(soil, gravity, depth, buried),
            front: self.front(soil, gravity, depth, (up, speed.dot(out))),
            back: self.back(soil, gravity, ground, &(lip, up, out, buried)),
        };
        Some(Lie { lip, up, out, buried, deep: depth, hold })
    }

    fn edge(&self, soil: &SoilParams, gravity: f64, depth: f64) -> f64 {
        let strip = Footing::new(self.blade.edge, self.width());
        bearing(&strip, soil, gravity, depth) * self.blade.edge.value() * self.width().value()
    }

    fn skin(&self, soil: &SoilParams, gravity: f64, depth: f64, buried: f64) -> f64 {
        let rest = 1.0 - libm::sin(soil.friction.value());
        let pressed = rest * soil.bank_density.value() * gravity * 0.5 * depth * libm::tan(soil.steel_friction.value());
        2.0 * self.width().value() * buried * (soil.adhesion.value() + pressed)
    }

    /// The passive wedge's push on the face, square to it, for a blade raised at `rate` up `up`'s slope: with what is left of its cohesion.
    fn front(&self, soil: &SoilParams, gravity: f64, depth: f64, (up, rate): (DVec3, f64)) -> f64 {
        let rake = libm::atan2(up.y, libm::hypot(up.x, up.z));
        let tool = Tool {
            rake: Radians::new(rake),
            depth: Meters::new(depth),
            slope: Radians::new(0.0),
            width: self.width(),
            crescents: true,
            unit_weight: PascalsPerMeter::new(soil.bank_density.value() * gravity),
            cohesion: soil.cohesion * self.bite.whole(),
            friction: soil.friction,
            tool_friction: soil.steel_friction,
            adhesion: soil.adhesion * self.bite.whole(),
            surcharge: Pascals::new(0.0),
            heaped: Newtons::new(0.0),
            density: soil.bank_density,
            speed: MetersPerSecond::new(rate.max(0.0)),
        };
        cut(&tool).map_or(0.0, |c| c.force.value() * libm::cos(soil.steel_friction.value()))
    }

    /// The bank behind the back's upper half, bearing on it.
    fn back(
        &self,
        soil: &SoilParams,
        gravity: f64,
        ground: &Ground,
        &(lip, up, out, buried): &(DVec3, DVec3, DVec3, f64),
    ) -> f64 {
        let at = lip + up * (0.75 * buried);
        let behind = at - out * (0.5 * CELL.value());
        let cell = CellPos::under(Meters::new(behind.x), Meters::new(behind.z));
        let depth = self.scoop.stood(ground, cell) - at.y;
        if depth.is_nan() || depth <= 0.0 {
            return 0.0;
        }
        let half = Footing::new(Meters::new(0.5 * buried), self.width());
        bearing(&half, soil, gravity, depth) * 0.5 * buried * self.width().value()
    }

    /// Phase 3: the cuts its edge made over the step; and what falls off it for being more than it holds. A blade in
    /// the ground holds no more than a blade out of it: soil beyond its heap is pushed aside by the back of the blade
    /// as it goes, and goes back to the ground it came from (`docs/decisions.md` §1117).
    pub fn commits(&mut self, world: &mut World, ground: &Ground) -> Vec<Commit> {
        let mut out = self.scoop.commits(world, ground);
        let (holds, has) = (self.heaped().value(), self.scoop.load.volume());
        if has > holds {
            let over = share(self.scoop.load.soil().total(), 1.0 - holds / has);
            out.extend(self.scoop.pour(world, over));
        }
        out
    }

    /// Phase 4: takes in `soil` the terrain cut for it. False, and nothing moved, as [`Load::fill`].
    pub fn fill(&mut self, world: &mut World, soil: &mut Ledger) -> bool {
        self.scoop.fill(world, soil, None)
    }

    /// Throws all it has from its edge at the speed that has, as parcels in flight.
    pub fn throw(&mut self, world: &mut World) -> Vec<Commit> {
        self.scoop.pour(world, u64::MAX)
    }
}

/// Terzaghi's bearing capacity of `soil` under `strip` at `depth`, Pa.
fn bearing(strip: &Footing, soil: &SoilParams, gravity: f64, depth: f64) -> f64 {
    let weight = PascalsPerMeter::new(soil.bank_density.value() * gravity);
    capacity(strip, Meters::new(depth), soil.cohesion, soil.friction, weight).value()
}
