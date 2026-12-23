//! Discs that roll through the ground on a shaft of their own: a plough's coulter, or a gang of a harrow's blades ([`kn_terrain_tool::Disc`]; `docs/decisions.md` §984).
//!
//! The shaft is a body on a bearing in the implement's frame. Four rows carry what the soil does to all its discs together.
//!
//! - **Along** their plane it resists them as they go, at the edge's and the rub's force, and never pushes them back.
//! - **Square** to it, it holds them up to the passive force of the soil their faces push, whichever way they push it: a harrow's blades are always pushing, so they take all of it,
//!   and a coulter that runs true takes none and steers like a rudder.
//! - **Up**, it bears them at the depth they stand at, `V(d)`. They come to a new depth as fast as they cut their way there, over half their chord.
//! - **At the rim** it holds the lowest point still up to its grip, which turns the shaft. Where the bearing has seized the rim is dragged along against all of it.
//!
//! A gang breaks the ground it passes to the depth its blades have turned over on the mean, the furrow of each, `A sin β`, over the way between them, and leaves it level and loose.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_terrain::Commit;
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::{Disc, DiscForce, Tool};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians, RadiansPerSecond,
};

use crate::cutter::{f64_of, whole};
use crate::tine::{Throw, Tine};

/// Under this speed they have no way of their own, m/s, and at this they come to a new depth as they stand.
const STILL: f64 = 1e-3;
const STANDS: f64 = 0.3;
/// The most places along the shaft that the ground is read at.
const PLACES: u32 = 5;
/// The least they are taken to be turned: soil pushes back on a flat disc's face as soon as it is pushed.
const TRUE: f64 = 1e-6;

/// Discs side by side on one shaft.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Discs {
    frame: BodyId,
    shaft: BodyId,
    /// The shaft's middle and its direction, in the frame.
    at: DVec3,
    axle: DVec3,
    disc: Disc,
    count: u32,
    /// How far apart they stand along the shaft, m.
    pitch: f64,
    /// Along, square, up and at the rim.
    rows: [ExternalRowId; 4],
    /// What breaks the ground, for blades that turn it.
    breaks: Option<Tine>,
    depth: f64,
    found: DiscForce,
}

impl Discs {
    /// `count` of `disc`, `pitch` apart on `shaft`, which turns in a bearing of `frame`, with its middle at `at` and its axle along `axle` there, square to the discs. Numbered `id` in the
    /// terrain's commits.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row.
    pub fn new(
        world: &mut World,
        (frame, shaft, id): (BodyId, BodyId, u32),
        (at, axle): (DVec3, DVec3),
        disc: Disc,
        (count, pitch): (u32, Meters),
    ) -> Result<Self, JointError> {
        let pose = world.pose(frame).ok_or(JointError::NoSuchBody)?;
        let point = pose.transform_point(at);
        let side = |body| [RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO }];
        let mut row = |body| world.add_external_row(&side(body), NONE);
        let rows = [row(frame)?, row(frame)?, row(frame)?, row(shaft)?];
        let axle = axle.normalize_or(DVec3::Z);
        let mut made = Self {
            frame,
            shaft,
            at,
            axle,
            disc,
            count,
            pitch: pitch.value(),
            rows,
            breaks: None,
            depth: 0.0,
            found: DiscForce::default(),
        };
        if disc.sphere.is_some() {
            let lip = made.lip(0.0);
            made.breaks =
                Some(Tine::new(world, (frame, id), lip, Radians::new(0.5), Throw::InPlace)?.that_only_breaks());
        }
        Ok(made)
    }

    /// How deep they stand.
    #[must_use]
    pub const fn depth(&self) -> Meters {
        Meters::new(self.depth)
    }

    /// The soil's force on one of them, as it was for the last step.
    #[must_use]
    pub const fn found(&self) -> &DiscForce {
        &self.found
    }

    /// The body they turn on.
    #[must_use]
    pub const fn shaft(&self) -> BodyId {
        self.shaft
    }

    /// How fast they turn on their shaft, as they roll ahead.
    #[must_use]
    pub fn turns(&self, world: &World) -> RadiansPerSecond {
        let spin = world.pose(self.frame).zip(world.velocity(self.shaft));
        RadiansPerSecond::new(spin.map_or(0.0, |(pose, (_, w))| -w.dot(level(pose.rotation * self.axle))))
    }

    /// What it draws back with against `way` (world), and bears up with, over the last step.
    #[must_use]
    pub fn draft(&self, world: &World, way: DVec3) -> [Newtons; 2] {
        let Some(pose) = world.pose(self.frame) else { return [Newtons::new(0.0); 2] };
        let axle = level(pose.rotation * self.axle);
        let plane = DVec3::Y.cross(axle);
        let force = |row: ExternalRowId| world.external_row_force(row).unwrap_or(0.0);
        let [along, square, up, rim] = self.rows.map(force);
        let push = plane * (along - rim) + axle * square;
        [Newtons::new(push.dot(way)), Newtons::new(up)]
    }

    /// The ground they turn over: a lip across all of them, `deep` under it.
    fn lip(&self, deep: f64) -> [DVec3; 2] {
        // Across the frame's way, its first end so that the lip looks forward.
        let across = DVec3::Z * (0.5 * f64::from(self.count) * self.pitch * self.axle.z.abs());
        let middle = self.at + DVec3::Y * (self.depth - self.disc.radius.value() - deep);
        [middle - across, middle + across]
    }

    /// Phase 1: what the soil does to them over the coming step. False where the world refused.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        let (Some(pose), Some((v, w))) = (world.pose(self.frame), world.velocity(self.frame)) else { return false };
        let middle = pose.transform_point(self.at);
        let axle = level(pose.rotation * self.axle);
        // The way they roll: ahead, by the frame.
        let plane = DVec3::Y.cross(axle);
        let moves = v + w.cross(middle - pose.position);
        let flat = DVec3::new(moves.x, 0.0, moves.z);
        let speed = flat.length();
        let r = self.disc.radius.value();
        let bottom = middle.y - r;
        let Some((stands, kind, state)) = self.meets(ground, middle, axle, plane) else { return false };
        self.depth = (stands - bottom).clamp(0.0, r);
        let turned = if speed > STILL { libm::asin((flat.dot(axle) / speed).abs().min(1.0)) } else { 0.0 };
        let disc = Disc { angle: Radians::new(turned.max(TRUE)), ..self.disc };
        let soil = state.soil(kind, Meters::new(self.depth));
        let density = soil.bank_density.value();
        let tool = Tool {
            rake: Radians::new(core::f64::consts::FRAC_PI_2),
            depth: Meters::new(self.depth),
            slope: Radians::new(0.0),
            width: self.disc.radius,
            crescents: true,
            unit_weight: PascalsPerMeter::new(density * world.settings().gravity.length()),
            cohesion: soil.cohesion,
            friction: soil.friction,
            tool_friction: soil.steel_friction,
            adhesion: soil.adhesion,
            surcharge: Pascals::new(0.0),
            heaped: Newtons::new(0.0),
            density: KilogramsPerCubicMeter::new(density),
            speed: MetersPerSecond::new(speed),
        };
        self.found = disc.force(&tool, self.count == 1);
        let [chord, area] = self.disc.segment(tool.depth);
        let n = f64::from(self.count);
        let DiscForce { along, square, up, grip } = self.found;
        let bears = if self.depth > 0.0 { n * up.value().max(0.0) / self.depth } else { 0.0 };
        let kinds = [
            ExternalKind::Resist { cap: n * along.value().max(0.0), rate: 0.0 },
            ExternalKind::Bounded { cap: n * square.value().max(0.0), slope: 0.0, rate: 0.0 },
            ExternalKind::Compliant {
                stiffness: bears,
                damping: bears * 0.5 * chord / speed.max(STANDS),
                position: -self.depth,
                least: 0.0,
                most: f64::INFINITY,
            },
            ExternalKind::Bounded { cap: n * grip.value().max(0.0), slope: 0.0, rate: 0.0 },
        ];
        let deep = DVec3::Y * (r - 0.5 * self.depth);
        let sides = [
            (self.frame, -plane, middle),
            (self.frame, -axle, middle - deep),
            (self.frame, DVec3::Y, middle),
            (self.shaft, plane, DVec3::new(middle.x, bottom, middle.z)),
        ];
        let mut ok = true;
        for ((row, kind), (body, force, point)) in self.rows.into_iter().zip(kinds).zip(sides) {
            let side = [RowSide::Body { body, force, point, moment: DVec3::ZERO }];
            let kind = if self.depth > 0.0 { kind } else { NONE };
            ok &= world.set_external_row_sides(row, &side) && world.set_external_row(row, kind);
        }
        // The furrow of each blade, over the way to the next.
        let (sin, cos) = (libm::sin(turned), libm::cos(turned));
        let turns = (area * sin / (self.pitch * cos).max(1e-9)).min(self.depth);
        let lip = self.lip(turns);
        if let Some(tine) = &mut self.breaks {
            tine.set_lip(lip);
            ok &= if self.depth > 0.0 { tine.prepare(world, ground) } else { tine.raise(world) };
        }
        ok
    }

    /// The ground they come onto: its height, a cell ahead of the last that they have turned over, on the mean along the shaft, and what it is of there and how it lies.
    fn meets(
        &self,
        ground: &Ground,
        middle: DVec3,
        axle: DVec3,
        plane: DVec3,
    ) -> Option<(f64, SoilKind, kn_terrain_soil::Condition)> {
        let r = self.disc.radius.value();
        let places = self.count.clamp(1, PLACES);
        let long = f64::from(self.count.saturating_sub(1)) * self.pitch;
        let [chord, _] = self.disc.segment(Meters::new(self.depth));
        let ahead = middle + plane * (0.5 * chord + CELL.value());
        let at = |i: u32| {
            let share = if places > 1 { f64::from(i) / f64::from(places - 1) - 0.5 } else { 0.0 };
            let p = ahead + axle * (share * long);
            CellPos::under(Meters::new(p.x), Meters::new(p.z))
        };
        let high = |cell: CellPos| f64_of(ground.solid_units(cell)) * UNIT.value();
        let stands = (0..places).map(|i| high(at(i))).sum::<f64>() / f64::from(places);
        let cell = at(places / 2);
        let under = 0.5 * (high(cell) + (middle.y - r).min(high(cell)));
        let kind = ground.kind_at(cell, whole(under / UNIT.value()))?;
        Some((stands, kind, ground.condition(cell)))
    }

    /// Phase 3: the ground they turned over.
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        self.breaks.as_mut().map_or_else(Vec::new, |t| t.commits(world, ground))
    }

    /// Phase 4: takes in `soil` the terrain cut for its number `id`, to lay back next step.
    pub fn fill(&mut self, id: u32, soil: &mut Ledger) -> bool {
        self.breaks.as_mut().filter(|t| t.id() == id).is_some_and(|t| t.fill(soil))
    }

    /// The soil it has to lay back.
    #[must_use]
    pub fn held(&self) -> Ledger {
        self.breaks.as_ref().map_or_else(Ledger::default, |t| *t.held())
    }
}

/// A row that holds nothing.
const NONE: ExternalKind = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };

/// `v` laid level, a unit long.
fn level(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z).normalize_or(DVec3::Z)
}

#[cfg(test)]
mod tests;
