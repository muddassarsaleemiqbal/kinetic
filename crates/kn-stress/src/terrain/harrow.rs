//! A power harrow with its packer roller behind a tractor (`docs/catalogue/farm.md`, `rotary_harrow_beam` and `packer_roller`): twelve rotors on one gear train,
//! geared together so that each turns against the next, and a 550 mm roller on arms behind them that firms what they stirred and sets how deep they go.
//!
//! The tractor is a drive that keeps its speed, as T4's machines have it. All else is bodies: the harrow hangs on the lower links' pins and floats on its roller; the
//! roller turns by the ground's grip on it; and each rotor is a holder and its two knives on a bearing of its own, geared to the next, the first turned by the
//! PTO through a slip clutch. A stone between two tines stops them, and the clutch slips until it is out.
//!
//! The roller's teeth pack with sticky clay as a tyre's lugs do ([`Mud`], §940). Its scrapers keep it clean; with them off it packs to its frame, stops
//! turning and drags, and the ground behind it is smeared, not firmed.
//!
//! The masses are a 3 m harrow's with its roller (Balsari and others, 2021: 1,323 kg, 550 mm); the clutch's setting and the gears' ratio are **estimates** of its class.

use kn_couple_terrain::{Shoe, Throw, Tine};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    Assembly, BodyDesc, BodyId, CouplingDesc, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion,
    Material, Part, Pose, RowSide, Shape, World,
};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_tool::Rotors;
use kn_terrain_world::{CellPos, World as Ground};
use kn_tyre::soft::Mud;
use kn_units::{Meters, Radians, RadiansPerSecond};

use super::{Machine, drawn};
use crate::Hasher;
use crate::save::part;
use crate::seen::{Moving, Piece, Roll};
use crate::traction::crawler::{body, box_inertia};

/// The tractor's mass, kg, and size, m, its belly's height, and its lower links' pins from its middle.
const TRACTOR: (f64, DVec3) = (7_000.0, DVec3::new(4.2, 1.4, 2.0));
const BELLY: f64 = 0.6;
const PINS: DVec3 = DVec3::new(-2.6, -0.7, 0.0);
/// The harrow's trough and its frame, kg and m, how far behind the pins its rotors stand and how high its middle over its tines' tips.
const TROUGH: (f64, DVec3) = (450.0, DVec3::new(0.6, 0.25, 3.0));
const ROTORS: f64 = 1.0;
const TINE: f64 = 0.29;
/// The roller: its mass, kg, radius, width and how far behind the rotors.
const ROLLER: (f64, f64, f64, f64) = (590.0, 0.275, 3.0, 0.75);
/// A rotor's holder, a steel disc: its radius and thickness, and a knife's depth from its back to its edge, m.
const HOLDER: [f64; 2] = [0.09, 0.05];
const KNIFE: f64 = 0.08;
/// Where the slip clutch lets go, at the rotors, N·m: 1,400 at a 1,000 rpm input's 2.43 reduction to 411 rpm.
const SLIPS: f64 = 1_400.0 * 1_000.0 / 411.0;
/// The loss in its gears and bearings, N·m at the rotors.
const LOSS: f64 = 60.0;
/// The grip of a stone jammed between two tines, N·m.
const JAMMED: f64 = 1.0e6;
/// The soil's grip on the roller's steel, and the pull that holds a drive to its speed, N.
const GRIPS: f64 = 0.4;
const PULLS: f64 = 6.0e4;
/// The roller's teeth, m; how full they are when the clay reaches the frame and holds the roller, and what it holds with, N·m.
const TEETH: f64 = 0.06;
const FULL: f64 = 0.95;
const HELD: f64 = 3.0e4;
/// Its tractor as it is drawn, T4's: each axle's place from its middle and its wheels' radius and width, m, how far aside they stand, how high its middle, and its links.
const WHEELS: [(f64, [f64; 2]); 2] = [(-1.0, [0.85, 0.6]), (1.6, [0.6, 0.4])];
const ASIDE: f64 = 0.95;
const HIGH: f64 = 1.65;
const LINKS: f64 = 0.4;
/// The harrow's gears: turns of its input shaft to one of the rotors.
const GEARED: f64 = 1_000.0 / 411.0;
/// How fast the drives come up, 1/s.
const COMES: f64 = 1.0;

/// How it is set and driven.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Works {
    /// How far under the roller's bottom its tines' tips are pinned, m.
    pub depth: f64,
    /// The rotors' speed, rad/s, and the tractor's, m/s.
    pub rotors: f64,
    /// The tractor's speed, m/s.
    pub speed: f64,
    /// Whether the scrapers behind its roller are on.
    pub scraped: bool,
}

impl Default for Works {
    /// 10 cm deep at 285 rpm and 6 km/h, its scrapers on.
    fn default() -> Self {
        Self { depth: 0.10, rotors: 285.0 * core::f64::consts::TAU / 60.0, speed: 6.0 / 3.6, scraped: true }
    }
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HarrowReading {
    /// How far it has gone, m, and how fast it goes, m/s.
    pub along: (f64, f64),
    /// The rotors' speed, rad/s, the torque on them, N·m, and its power, W.
    pub rotors: (f64, f64, f64),
    /// How deep its tines are under the ground as it was, m.
    pub depth: f64,
    /// Its rotors' draft, N, and the load on its roller, N.
    pub draft: f64,
    /// The load on its roller, N.
    pub roller: f64,
    /// Whether its clutch slips.
    pub slips: bool,
    /// How full of clay its roller's teeth are, 0 to 1, and what the roller drags with, N.
    pub clay: (f64, f64),
}

/// Twelve rotors under the trough at `middle`, each on a bearing of its own and geared to turn against the one before it; the first one's bearing. A quarter turn apart, each
/// one's knives pass between the next's.
fn rotors(world: &mut World, id: u32, (trough, middle): (BodyId, DVec3)) -> Option<JointId> {
    let Rotors { count, tines, radius, thick } = Rotors::THREE_METRES;
    let pitch = TROUGH.1.z / f64::from(count);
    let [round, flat] = HOLDER;
    let up = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let disc = Shape::Cylinder { half_length: Meters::new(0.5 * flat), radius: Meters::new(round) };
    let mut made = vec![(Part { shape: disc, at: DVec3::Y * (0.5 * flat), turn: up }, Material::STEEL)];
    for k in 0..tines {
        let turn = DQuat::from_rotation_y(core::f64::consts::TAU * f64::from(k) / f64::from(tines));
        let shape = Shape::cuboid(DVec3::new(thick.value(), TINE, KNIFE));
        made.push((Part { shape, at: turn * DVec3::new(radius.value(), -0.5 * TINE, 0.0), turn }, Material::STEEL));
    }
    let made = Assembly::of(&made)?;
    let mut first: Option<JointId> = None;
    let mut before: Option<JointId> = None;
    for n in 0..count {
        let under = DVec3::new(0.0, -0.5 * TROUGH.1.y, (f64::from(n) + 0.5) * pitch - 0.5 * TROUGH.1.z);
        let apart = if n % 2 == 0 { 0.0 } else { core::f64::consts::PI / f64::from(tines) };
        let stands = Pose::new(middle + under, DQuat::from_rotation_y(apart));
        let like = BodyDesc::dynamic(disc, Material::STEEL, stands);
        let (body, own) = world.add_assembly(&made, &like).ok()?;
        world.set_group(body, id);
        let mut desc = JointDesc::new(JointKind::Hinge { limits: None }, under, DVec3::ZERO, DVec3::Y);
        let (at, to) = (Pose::new(under, stands.rotation * own.rotation), own.inverse());
        desc.anchor_child = to.transform_point(DVec3::ZERO);
        desc.frame_child = at.rotation.inverse() * desc.frame_parent;
        let bearing = world.add_joint(trough, body, &desc).ok()?;
        if let Some(last) = before {
            world.add_coupling(&CouplingDesc { terms: vec![(last, 1.0), (bearing, 1.0)] }).ok()?;
        }
        first = first.or(Some(bearing));
        before = Some(bearing);
    }
    first
}

/// The harrow behind its tractor.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Harrow {
    works: Works,
    tractor: BodyId,
    trough: BodyId,
    roller: BodyId,
    /// The first rotor's bearing; the others go with it by their gears.
    shaft: JointId,
    axle: JointId,
    /// The tractor's drive, the PTO's clutch, the soil on the rotors, the roller's grip, the clay that holds it, and the ground it then drags over.
    rows: [ExternalRowId; 6],
    tine: Tine,
    shoe: Shoe,
    mud: Mud,
    from: f64,
    ends: f64,
    goes: f64,
    turns: f64,
    jam: bool,
    up: bool,
    #[serde(skip)]
    reading: HarrowReading,
}

impl Harrow {
    /// Numbered `id`, over the line `z`, from `from` to `ends` along x, on flat ground at height zero. `None` if a part cannot be built.
    #[must_use]
    pub fn new(world: &mut World, id: u32, works: Works, (z, from, ends): (f64, f64, f64)) -> Option<Self> {
        let level = |x: f64, y: f64| Pose::at(DVec3::new(x, y, z));
        let (mass, size) = TRACTOR;
        let at = level(from, BELLY + 0.5 * size.y);
        let tractor = body(world, (mass, size), box_inertia(mass, size), at, id)?;
        // It rides level at its height: its wheels are T4's to show.
        for (axis, turn) in [(DVec3::Y, false), (DVec3::Z, false), (DVec3::X, true), (DVec3::Y, true), (DVec3::Z, true)]
        {
            let (force, moment) = if turn { (DVec3::ZERO, axis) } else { (axis, DVec3::ZERO) };
            let side = RowSide::Body { body: tractor, force, point: at.position, moment };
            world.add_external_row(&[side], ExternalKind::Bounded { cap: 1.0e8, slope: 0.0, rate: 0.0 }).ok()?;
        }
        let pins = at.position + PINS;
        // Let down, its roller on the ground and its tines' tips `depth` under it.
        let middle = DVec3::new(pins.x - ROTORS, TINE + 0.5 * TROUGH.1.y - works.depth, z);
        let trough = body(world, TROUGH, box_inertia(TROUGH.0, TROUGH.1), Pose::at(middle), id)?;
        let hinge = |a: DVec3, b: DVec3, axis: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, a, b, axis);
        world.add_joint(tractor, trough, &hinge(PINS, pins - middle, DVec3::Z)).ok()?;
        let (m, r, wide, behind) = ROLLER;
        let on_arms = DVec3::new(-behind, r + works.depth - TINE - 0.5 * TROUGH.1.y, 0.0);
        let across = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        let shape = Shape::Cylinder { half_length: Meters::new(0.5 * wide), radius: Meters::new(r) };
        let density = kn_units::KilogramsPerCubicMeter::new(m / shape.volume().value());
        let steel = Material { density, ..Material::STEEL };
        let roller = world.add_body(&BodyDesc::dynamic(shape, steel, Pose::new(middle + on_arms, across))).ok()?;
        world.set_group(roller, id);
        let mut desc = hinge(on_arms, DVec3::ZERO, DVec3::Z);
        desc.frame_child = across.inverse() * desc.frame_child;
        let axle = world.add_joint(trough, roller, &desc).ok()?;
        let shaft = rotors(world, id, (trough, middle))?;
        let tips = DVec3::new(0.0, -0.5 * TROUGH.1.y - TINE, 0.0);
        let half = DVec3::Z * (0.5 * TROUGH.1.z);
        let rake = Radians::new(core::f64::consts::FRAC_PI_2);
        let tine = Tine::new(world, (trough, id * 100 + 51), [tips - half, tips + half], rake, Throw::InPlace).ok()?;
        let shoe = Shoe::wheel(world, (trough, id * 100 + 1), on_arms, [Meters::new(r), Meters::new(wide)]).ok()?;
        let still = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let turning = |joint| RowSide::Joint { joint, j: DVec3::X };
        let ahead = RowSide::Body { body: tractor, force: DVec3::X, point: at.position, moment: DVec3::ZERO };
        let over = RowSide::Body {
            body: roller,
            force: DVec3::X,
            point: middle + on_arms - DVec3::Y * r,
            moment: DVec3::ZERO,
        };
        let rows = [ahead, turning(shaft), turning(shaft), turning(axle), turning(axle), over]
            .map(|side| world.add_external_row(&[side], still).ok());
        let [Some(drive), Some(clutch), Some(soil), Some(grip), Some(clay), Some(drag)] = rows else { return None };
        let rows = [drive, clutch, soil, grip, clay, drag];
        Some(Self {
            works,
            tractor,
            trough,
            roller,
            shaft,
            axle,
            rows,
            tine: tine.that_stirs(Rotors::THREE_METRES),
            shoe,
            mud: Mud::default(),
            from,
            ends,
            goes: 0.0,
            turns: 0.0,
            jam: false,
            up: false,
            reading: HarrowReading::default(),
        })
    }

    /// Puts a stone between two of its tines, or takes it out, and says whether one is there.
    pub const fn stone(&mut self) -> bool {
        self.jam = !self.jam;
        self.jam
    }

    /// What it shows now.
    #[must_use]
    pub const fn reading(&self) -> HarrowReading {
        self.reading
    }

    /// Packs the roller's teeth with the clay it rolls on over the coming step; the ground's grip on it, `tan φ`, once that holds it.
    fn packs(&mut self, world: &World, ground: &Ground) -> Option<f64> {
        if self.works.scraped {
            self.mud = Mud::default();
            return None;
        }
        let at = world.pose(self.roller)?.position;
        let cell = CellPos::under(Meters::new(at.x), Meters::new(at.z));
        let kind = ground.kind_at(cell, ground.solid_units(cell))?;
        let (_, spin) = self.angle(world, self.axle);
        let on = Some((kind, f64::from(ground.moisture(cell)) / 255.0));
        let size = (Meters::new(TEETH), Meters::new(ROLLER.1));
        self.mud.turn(size, on, (spin, world.settings().step.value()));
        (self.mud.packed() > FULL).then(|| libm::tan(kind.params().friction.value()))
    }

    fn angle(&self, world: &World, joint: JointId) -> (f64, f64) {
        match world.joint_motion(joint) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => (0.0, 0.0),
        }
    }
}

impl Machine for Harrow {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let dt = world.settings().step.value();
        let x = world.pose(self.tractor).map_or(0.0, |p| p.position.x);
        self.up |= x > self.ends;
        let to = if self.up { 0.0 } else { self.works.speed };
        let step = |now: f64, to: f64, most: f64| now + (to - now).clamp(-COMES * most * dt, COMES * most * dt);
        self.turns = step(self.turns, self.works.rotors, self.works.rotors);
        // Its rotors turn before it goes.
        if self.turns >= 0.99 * self.works.rotors {
            self.goes = step(self.goes, to, self.works.speed);
        }
        let (_, omega) = self.angle(world, self.shaft);
        self.tine.turn(RadiansPerSecond::new(omega));
        let _ = self.tine.prepare(world, ground) && self.shoe.prepare(world, ground);
        let soil = if self.jam { JAMMED } else { self.tine.stirred().torque.value() + LOSS };
        let load = self.shoe.force(world).map_or(0.0, |f| f.value());
        let rolls = world.velocity(self.trough).map_or(0.0, |(v, _)| -v.x / ROLLER.1);
        let drags = self.packs(world, ground);
        let bounded = |cap: f64, rate: f64| ExternalKind::Bounded { cap, slope: 0.0, rate };
        let kinds = [
            bounded(PULLS, self.goes),
            bounded(SLIPS, self.turns),
            bounded(soil, 0.0),
            bounded(if drags.is_some() { 0.0 } else { GRIPS * load.max(0.0) * ROLLER.1 }, rolls),
            bounded(if drags.is_some() { HELD } else { 0.0 }, 0.0),
            bounded(drags.unwrap_or(0.0) * load.max(0.0), 0.0),
        ];
        for (row, kind) in self.rows.into_iter().zip(kinds) {
            world.set_external_row(row, kind);
        }
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.tine.commits(world, ground));
        out.extend(self.shoe.commits(world, ground));
        let pose = world.pose(self.trough).unwrap_or(Pose::IDENTITY);
        let tip = pose.transform_point(DVec3::Y * (-0.5 * TROUGH.1.y - TINE));
        let (_, omega) = self.angle(world, self.shaft);
        let torque = world.external_row_force(self.rows[1]).unwrap_or(0.0);
        self.reading = HarrowReading {
            along: (
                world.pose(self.tractor).map_or(0.0, |p| p.position.x) - self.from,
                world.velocity(self.tractor).map_or(0.0, |(v, _)| v.x),
            ),
            rotors: (omega, torque, torque * omega),
            depth: -tip.y,
            draft: self.tine.draft(world).value(),
            roller: self.shoe.force(world).map_or(0.0, |f| f.value()),
            slips: omega < 0.9 * self.turns && torque.abs() > 0.99 * SLIPS,
            clay: (self.mud.packed(), world.external_row_force(self.rows[5]).unwrap_or(0.0).abs()),
        };
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.tine.id() == id && self.tine.fill(soil)
    }

    fn carried(&self) -> Ledger {
        *self.tine.held()
    }

    fn show(&self, world: &World, out: &mut Moving) {
        let (Some(body), Some(trough)) = (world.pose(self.tractor), world.pose(self.trough)) else { return };
        out.clad.push(self.tractor);
        // T4's tractor, whose wheels stand on the ground here: this one's body rides at its height by itself.
        let ([rear, front], [big, small]) = (WHEELS.map(|(x, _)| x), WHEELS.map(|(_, size)| size));
        let on = body.compose(&Pose::at(DVec3::Y * (HIGH - body.position.y)));
        let axles = [(rear, big), (front, small)].map(|(x, [radius, _])| DVec3::new(x, radius - HIGH, 0.0));
        drawn::tractor(&on, axles, out);
        drawn::guards(&on, axles[0], out);
        let goes = world.velocity(self.tractor).map_or(0.0, |(v, _)| v.x);
        for (axle, size) in axles.into_iter().zip([big, small]) {
            for z in [-ASIDE, ASIDE] {
                let at = on.compose(&Pose::at(axle.with_z(z)));
                out.wheels.push(Roll::new(size, at, ((body.position.x - self.from) / size[0], goes / size[0])));
            }
        }
        // Its lower links to the pins the harrow hangs on, and the shaft that turns the first rotor.
        let pins = body.transform_point(PINS);
        for z in [-LINKS, LINKS] {
            let ends = [axles[0] - DVec3::Y * 0.25, on.inverse().transform_point(pins)].map(|p| p.with_z(z));
            out.beam(&on, Piece::Steel, (ends, DVec3::Z), [0.09, 0.05]);
        }
        let ends = [on.transform_point(axles[0]), trough.position + DVec3::Y * TROUGH.1.y];
        let way = ends[1] - ends[0];
        let turned = DQuat::from_rotation_x(self.angle(world, self.shaft).0 * GEARED);
        let shaft = Pose::new(
            0.5 * (ends[0] + ends[1]),
            DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X)) * turned,
        );
        out.blocks(&shaft, &[(Piece::Steel, [way.length(), 0.09, 0.05], [0.0; 3])]);
    }

    fn describe(&self) -> String {
        let r = &self.reading;
        let clutch = if r.slips { ", its clutch slipping on a stone" } else { "" };
        let clay = match r.clay {
            (full, drag) if full > FULL => format!(", CLOGGED with clay and dragging with {:.1} kN", 1e-3 * drag),
            (full, _) if full > 0.01 => format!(", its teeth {:.0} % full of clay", 100.0 * full),
            _ => String::new(),
        };
        format!(
            "power harrow: {:.1} cm deep, rotors {:.0} rpm at {:.1} kW, {:.1} kN on its roller{clay}{clutch}",
            100.0 * r.depth,
            r.rotors.0 * 60.0 / core::f64::consts::TAU,
            1e-3 * r.rotors.2,
            1e-3 * r.roller
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a power harrow")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a power harrow")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.goes);
        h.f64(self.turns);
        h.f64(self.mud.packed());
    }
}

#[cfg(test)]
mod tests;
