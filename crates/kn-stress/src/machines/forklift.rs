//! A 2.5 t counterbalanced forklift and what lies on its forks (`docs/catalogue/lifting.md`, `forks`): nothing holds the load but its weight and what the pallet rubs on the steel.
//!
//! It is a see-saw on its front axle: what is on the forks against its own weight behind it. Too much, or too far out, and its back wheels leave the ground. Its load slides off
//! ahead when it brakes harder than its pallet's friction holds, so a driver tilts the mast back first; and the forks carry it as two cantilevers, bent where they
//! meet the carriage, by its weight times how far out it lies.
//!
//! Every part is a body on the solver's contacts: four wheels on the floor, the rear two on an axle that rocks; the mast on its tilt pins; the carriage in the mast; two forks
//! welded to it ([`Member`]); and a crate wrapped to its pallet. Their sizes are a 2.5 t truck's of its class (ISO 2328 carriage class 2, forks 100 × 40 × 1,070 mm, rated at 500 mm out);
//! its mass, its balance and its drives are **estimates** of it.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    Assembly, BodyDesc, BodyId, Ductility, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion,
    Material, Member, Part, Pose, RowSide, Section, Settings, Shape, World,
};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, Seconds};

const DT: f64 = 1.0 / 240.0;
/// Its frame without its counterweight, and the counterweight: each its size, m, mass, kg, and middle from under the front axle.
const FRAME: (DVec3, f64, DVec3) = (DVec3::new(1.9, 0.5, 1.05), 1_250.0, DVec3::new(-0.95, 0.55, 0.0));
const COUNTER: (DVec3, f64, DVec3) = (DVec3::new(0.45, 0.75, 1.03), 1_500.0, DVec3::new(-1.95, 0.78, 0.0));
/// The wheels: radius and width, m, mass, kg, and how far either side they stand; the front ones, then the rear; and the wheelbase.
const WHEELS: [(f64, f64, f64, f64); 2] = [(0.33, 0.20, 75.0, 0.48), (0.25, 0.15, 40.0, 0.45)];
const BASE: f64 = 1.62;
/// The rear axle's beam, which rocks about its middle: size and mass.
const BEAM: (DVec3, f64) = (DVec3::new(0.12, 0.12, 0.7), 90.0);
/// The mast: its size, mass and its pins and middle from under the front axle.
const MAST: (DVec3, f64) = (DVec3::new(0.14, 2.1, 0.72), 480.0);
const PINS: DVec3 = DVec3::new(0.02, 0.33, 0.0);
const STANDS: DVec3 = DVec3::new(0.20, 1.15, 0.0);
/// How far the mast tilts ahead and back, rad, and lifts, m.
const TILTS: [f64; 2] = [-0.10, 0.17];
const LIFTS: f64 = 3.0;
/// The carriage and a fork: size and mass.
const CARRIAGE: (DVec3, f64) = (DVec3::new(0.08, 0.5, 0.95), 130.0);
const FORK: DVec3 = DVec3::new(1.07, 0.04, 0.10);
/// How far either side the forks stand, and how high they start over the floor.
const APART: f64 = 0.21;
const LOW: f64 = 0.15;
/// The tilt's, the lift's and the drive's speed, rad/s and m/s, and what each gives: N·m, N, and N·m on its front axle.
const TILT: (f64, f64) = (0.06, 9.0e4);
const LIFT: (f64, f64) = (0.45, 6.0e4);
const DRIVE: (f64, f64) = (4.0, 2_600.0);
/// What its brakes hold a front wheel with, N·m, and how fast its drive comes on, m/s².
const BRAKES: f64 = 3_500.0;
const COMES: f64 = 1.5;
/// Its pallet, a European one without its nails: 1.2 m along the forks, 0.8 across, 25 kg.
pub(super) const PALLET: DVec3 = DVec3::new(1.2, 0.144, 0.8);
/// The crate wrapped to it.
const CRATE: DVec3 = DVec3::new(1.0, 0.9, 0.8);
/// The forks' steel: a heat-treated chromium steel, 42CrMo4 at some 650 MPa of yield and 900 MPa.
pub(super) const HARDENED: Material = Material {
    yield_strength: Pascals::new(650.0e6),
    ultimate_strength: Pascals::new(900.0e6),
    friction: 0.35,
    ..Material::STEEL
};

/// What is on its pallet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Freight {
    /// Its mass, kg.
    pub mass: f64,
    /// How far out from the forks' heels its middle lies, m.
    pub out: f64,
    /// What the pallet rubs on the forks: dry wood on steel, 1, or less for wet or greasy ones.
    pub grips: f64,
}

impl Default for Freight {
    /// What it is rated for, dry.
    fn default() -> Self {
        Self { mass: 2_475.0, out: 0.62, grips: 1.0 }
    }
}

/// Its levers, each -1 to 1, and its brake pedal.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drives {
    /// Ahead or back.
    pub go: f64,
    /// Mast back or ahead.
    pub tilt: f64,
    /// Forks up or down.
    pub lift: f64,
    /// Whether the brake is on.
    pub brake: bool,
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ForkliftReading {
    /// Its speed, m/s.
    pub speed: f64,
    /// How far the mast leans back, degrees, and how high the forks are, m.
    pub mast: (f64, f64),
    /// The stress at the worse fork's heel over the last quarter second, MPa, and that over its yield.
    pub forks: (f64, f64),
    /// How far its load has slid out along the forks since it was laid there, m, and whether it is still on them.
    pub load: (f64, bool),
    /// How far its back wheels are off the floor, m.
    pub up: f64,
}

/// The truck and its load.
pub struct Forklift {
    world: World,
    frame: BodyId,
    mast: BodyId,
    rear: BodyId,
    pallet: BodyId,
    forks: [JointId; 2],
    arms: BodyId,
    tilts: JointId,
    rises: JointId,
    /// The drive on each front wheel, the brake on each, the tilt and the lift.
    rows: [ExternalRowId; 6],
    levers: Drives,
    speeds: [f64; 3],
    laid: f64,
    /// The bending at each fork's heel over the last quarter second, N·m.
    bends: [f64; 2],
    time: f64,
}

pub(super) fn block(world: &mut World, (size, mass): (DVec3, f64), material: Material, at: DVec3) -> Option<BodyId> {
    let density = KilogramsPerCubicMeter::new(mass / (size.x * size.y * size.z));
    let desc = BodyDesc::dynamic(Shape::cuboid(size), Material { density, ..material }, Pose::at(at));
    world.add_body(&desc).ok()
}

/// A joint between `(parent, child)`, neither turned, at world point `at`, its x along world `axis`.
pub(super) fn joint(
    world: &mut World,
    (parent, child): (BodyId, BodyId),
    kind: JointKind,
    at: DVec3,
    axis: DVec3,
) -> Option<JointDesc> {
    let (p, c) = (world.pose(parent)?, world.pose(child)?);
    let mut desc = JointDesc::new(kind, p.inverse().transform_point(at), c.inverse().transform_point(at), axis);
    let turn = DQuat::from_rotation_arc(DVec3::X, axis);
    desc.frame_parent = p.rotation.inverse() * turn;
    desc.frame_child = c.rotation.inverse() * turn;
    Some(desc)
}

/// A wheel of row `n` of [`WHEELS`] on `(holder, at)`, with its hinge.
fn wheel(world: &mut World, n: usize, (holder, at): (BodyId, DVec3)) -> Option<(BodyId, JointId)> {
    let (r, w, m, _) = *WHEELS.get(n)?;
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * w), radius: Meters::new(r) };
    let density = KilogramsPerCubicMeter::new(m / shape.volume().value());
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let desc = BodyDesc::dynamic(shape, Material { density, ..Material::RUBBER }, Pose::new(at, turn));
    let body = world.add_body(&desc).ok()?;
    let hinge = joint(world, (holder, body), JointKind::Hinge { limits: None }, at, DVec3::Z)?;
    let hinge = world.add_joint(holder, body, &hinge).ok()?;
    Some((body, hinge))
}

/// A pallet, a deck on three stringers along the forks, with a crate of `mass` wrapped to it.
pub(super) fn pallet(world: &mut World, at: DVec3, mass: f64) -> Option<BodyId> {
    let wood = Material { density: KilogramsPerCubicMeter::new(470.0), ..Material::WOOD };
    let deck = 0.022;
    let mut parts = vec![(
        Part {
            shape: Shape::cuboid(DVec3::new(PALLET.x, deck, PALLET.z)),
            at: DVec3::Y * (0.5 * (PALLET.y - deck)),
            turn: DQuat::IDENTITY,
        },
        wood,
    )];
    for z in [-1.0, 0.0, 1.0] {
        let size = DVec3::new(PALLET.x, PALLET.y - deck, 0.10);
        let at = DVec3::new(0.0, -0.5 * deck, z * 0.5 * (PALLET.z - size.z));
        parts.push((Part { shape: Shape::cuboid(size), at, turn: DQuat::IDENTITY }, wood));
    }
    let crate_of =
        Material { density: KilogramsPerCubicMeter::new(mass / (CRATE.x * CRATE.y * CRATE.z)), ..Material::WOOD };
    let on = DVec3::Y * (0.5 * (PALLET.y + CRATE.y));
    parts.push((Part { shape: Shape::cuboid(CRATE), at: on, turn: DQuat::IDENTITY }, crate_of));
    let like = BodyDesc::dynamic(Shape::cuboid(PALLET), wood, Pose::at(at));
    Some(world.add_assembly(&Assembly::of(&parts)?, &like).ok()?.0)
}

impl Forklift {
    /// The truck standing on level concrete, its forks low, with `freight` on them. `None` if a part cannot be built.
    #[must_use]
    pub fn new(freight: Freight) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let floor = Shape::cuboid(DVec3::new(120.0, 1.0, 40.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).ok()?;
        let steel = Material::STEEL;
        let frame = block(&mut world, (FRAME.0, FRAME.1), steel, FRAME.2)?;
        let counter = block(&mut world, (COUNTER.0, COUNTER.1), steel, COUNTER.2)?;
        let weld = joint(&mut world, (frame, counter), JointKind::Fixed, COUNTER.2, DVec3::X)?;
        world.add_joint(frame, counter, &weld).ok()?;
        let hinge = |low: f64, high: f64| JointKind::Hinge { limits: Some([low, high].map(kn_units::Radians::new)) };
        let mut own = vec![frame, counter];
        let mut hubs = Vec::new();
        for z in [-1.0, 1.0] {
            let (r, .., aside) = WHEELS[0];
            let (body, hub) = wheel(&mut world, 0, (frame, DVec3::new(0.0, r, z * aside)))?;
            own.push(body);
            hubs.push(hub);
        }
        let middle = DVec3::new(-BASE, WHEELS[1].0, 0.0);
        let beam = block(&mut world, BEAM, steel, middle)?;
        let rocks = joint(&mut world, (frame, beam), hinge(-0.06, 0.06), middle, DVec3::X)?;
        world.add_joint(frame, beam, &rocks).ok()?;
        own.push(beam);
        for z in [-1.0, 1.0] {
            own.push(wheel(&mut world, 1, (beam, middle + DVec3::Z * (z * WHEELS[1].3)))?.0);
        }
        let rear = *own.last()?;
        let mast = block(&mut world, MAST, steel, STANDS)?;
        let pins = joint(&mut world, (frame, mast), hinge(TILTS[0], TILTS[1]), PINS, DVec3::Z)?;
        let tilts = world.add_joint(frame, mast, &pins).ok()?;
        let heel = DVec3::new(STANDS.x + 0.5 * MAST.0.x + CARRIAGE.0.x, LOW + 0.5 * FORK.y, 0.0);
        let back = heel + DVec3::new(-0.5 * CARRIAGE.0.x, 0.5 * CARRIAGE.0.y - 0.5 * FORK.y, 0.0);
        let arms = block(&mut world, CARRIAGE, steel, back)?;
        let up = JointKind::Slider { limits: Some([Meters::new(-0.04), Meters::new(LIFTS)]) };
        let slides = joint(&mut world, (mast, arms), up, back, DVec3::Y)?;
        let rises = world.add_joint(mast, arms, &slides).ok()?;
        own.extend([mast, arms]);
        let section = Section::Rectangle { y: Meters::new(FORK.y), z: Meters::new(FORK.z) };
        let tines = HARDENED;
        let tines = Material { friction: tines.friction * freight.grips, ..tines };
        let mut forks = Vec::new();
        for z in [-APART, APART] {
            let root = heel + DVec3::Z * z;
            let mass = 7_850.0 * FORK.x * FORK.y * FORK.z;
            let fork = block(&mut world, (FORK, mass), tines, root + DVec3::X * (0.5 * FORK.x))?;
            let weld = joint(&mut world, (arms, fork), JointKind::Fixed, root, DVec3::X)?;
            let weld = world.add_joint(arms, fork, &weld.with_member(Member { section, material: tines })).ok()?;
            let _ = world.set_joint_ductility(weld, Some(Ductility::S960));
            own.push(fork);
            forks.push(weld);
        }
        for (n, a) in own.iter().enumerate() {
            for b in own.iter().skip(n + 1) {
                world.ignore_contacts(*a, *b);
            }
        }
        // The pallet's deck rests on the forks, its stringers either side of each.
        let deck_low = 0.5 * PALLET.y - 0.022;
        let at = DVec3::new(heel.x + freight.out, heel.y + 0.5 * FORK.y - deck_low, 0.0);
        let pallet = pallet(&mut world, at, freight.mass)?;
        let mut drive = |joint: JointId, cap: f64| {
            let side = RowSide::Joint { joint, j: DVec3::X };
            world.add_external_row(&[side], ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }).ok()
        };
        let [left, right] = [*hubs.first()?, *hubs.get(1)?];
        let rows = [
            drive(left, 0.0)?,
            drive(right, 0.0)?,
            drive(left, 0.0)?,
            drive(right, 0.0)?,
            drive(tilts, TILT.1)?,
            drive(rises, LIFT.1)?,
        ];
        let mut truck = Self {
            world,
            frame,
            mast,
            rear,
            pallet,
            forks: [*forks.first()?, *forks.get(1)?],
            arms,
            tilts,
            rises,
            rows,
            levers: Drives::default(),
            speeds: [0.0; 3],
            laid: 0.0,
            bends: [0.0; 2],
            time: 0.0,
        };
        truck.laid = truck.out();
        Some(truck)
    }

    /// Puts its levers and its pedal at `to`.
    pub const fn hold(&mut self, to: Drives) {
        self.levers = to;
    }

    /// The world, to read.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// How far out along the forks the pallet lies from the carriage, m.
    fn out(&self) -> f64 {
        let at = |b: BodyId| self.world.pose(b).unwrap_or(Pose::IDENTITY);
        at(self.arms).inverse().transform_point(at(self.pallet).position).x
    }

    fn motion(&self, joint: JointId) -> f64 {
        match self.world.joint_motion(joint) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            Some(JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => 0.0,
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let Drives { go, tilt, lift, brake } = self.levers;
        let wants = [go * DRIVE.0, tilt * TILT.0, lift * LIFT.0];
        for ((now, to), comes) in self.speeds.iter_mut().zip(wants).zip([COMES, 0.2, 0.5]) {
            *now += (to - *now).clamp(-comes * DT, comes * DT);
        }
        let [ahead, tilts, lifts] = self.speeds;
        if brake {
            self.speeds[0] = self.world.velocity(self.frame).map_or(0.0, |v| v.0.x);
        }
        let row = |cap: f64, rate: f64| ExternalKind::Bounded { cap, slope: 0.0, rate };
        // Rolling ahead, a wheel turns against the hinge's z.
        let turns = -ahead / WHEELS[0].0;
        let (pull, holds) = if brake { (0.0, BRAKES) } else { (0.5 * DRIVE.1, 0.0) };
        let kinds = [
            row(pull, turns),
            row(pull, turns),
            row(holds, 0.0),
            row(holds, 0.0),
            row(TILT.1, tilts),
            row(LIFT.1, lifts),
        ];
        for (id, kind) in self.rows.into_iter().zip(kinds) {
            self.world.set_external_row(id, kind);
        }
        self.world.step();
        for (bends, &fork) in self.bends.iter_mut().zip(&self.forks) {
            let now = self.world.joint_load(fork).map_or(0.0, |l| l.bending().value());
            *bends += (now - *bends) * (4.0 * DT);
        }
        self.time += DT;
    }

    /// One 60 fps frame of four steps.
    pub fn frame(&mut self) {
        (0..4).for_each(|_| self.step());
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }

    /// What it shows now.
    #[must_use]
    pub fn reading(&self) -> ForkliftReading {
        let heel = self.bends.iter().copied().fold(0.0, f64::max) / (FORK.z * FORK.y * FORK.y / 6.0);
        let y = |b: BodyId| self.world.pose(b).map_or(0.0, |p| p.position.y);
        let out = self.out();
        let arms = self.world.pose(self.arms).unwrap_or(Pose::IDENTITY);
        let on = self.world.pose(self.pallet).is_some_and(|p| {
            let at = arms.inverse().transform_point(p.position);
            at.x < 0.5 * CARRIAGE.0.x + FORK.x + 0.05 && at.y > -0.6 * CARRIAGE.0.y
        });
        ForkliftReading {
            speed: self.world.velocity(self.frame).map_or(0.0, |v| v.0.x),
            mast: (self.motion(self.tilts).to_degrees(), LOW + self.motion(self.rises)),
            forks: (1e-6 * heel, heel / HARDENED.yield_strength.value()),
            load: (out - self.laid, on),
            up: (y(self.rear) - WHEELS[1].0).max(0.0),
        }
    }

    /// The most its forks may carry `out` m from their heels before its back wheels lift, kg: its own weights' moment about the front axle over the load's.
    #[must_use]
    pub fn tips_at(out: f64) -> f64 {
        let own = [
            (FRAME.1, FRAME.2.x),
            (COUNTER.1, COUNTER.2.x),
            (BEAM.1 + 2.0 * WHEELS[1].2, -BASE),
            (MAST.1, STANDS.x),
            (CARRIAGE.1, STANDS.x + 0.5 * MAST.0.x + 0.5 * CARRIAGE.0.x),
            (2.0 * 7_850.0 * FORK.x * FORK.y * FORK.z, STANDS.x + 0.5 * MAST.0.x + CARRIAGE.0.x + 0.5 * FORK.x),
        ];
        let behind: f64 = own.iter().map(|(m, x)| -m * x).sum();
        behind / (STANDS.x + 0.5 * MAST.0.x + CARRIAGE.0.x + out)
    }

    /// The mast, for a camera to follow.
    #[must_use]
    pub const fn mast(&self) -> BodyId {
        self.mast
    }
}

#[cfg(test)]
mod tests;
