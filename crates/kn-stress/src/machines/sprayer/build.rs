//! The sprayer's bodies and joints.

use kn_couple_traction::{Road, Tyre};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Compliance, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, MassProperties, Material,
    Payload, Pose, RowSide, Settings, Shape, World,
};
use kn_storage::tank::{Shape as Vessel, Tank, TankSpec};
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian,
    NewtonSecondsPerMeter, NewtonsPerMeter, Seconds,
};

use super::boom::{INNER, OUTER, REACH, Side, TIP, Truss, UNDER};
use super::dose::Laid;
use super::{CENTRES, DAMPS, DT, Field, G, LONG, Lies, PIVOT, Parts, RIDES, SPEED, Sprayer, SprayerReading, TRACK};
use crate::rig::cylinder;
use crate::traction::crawler::{body, box_inertia};

/// The tractor, kg and m, and its drawbar's pin from its middle.
const TRACTOR: (f64, DVec3) = (7_000.0, DVec3::new(4.2, 1.4, 1.6));
const PIN: DVec3 = DVec3::new(-2.6, -0.7, 0.0);
/// How high the tractor's middle stands, m, and that pin.
pub(super) const STANDS: (f64, DVec3) = (0.7 + 0.5 * TRACTOR.1.y, PIN);
/// That pin from the chassis's middle.
pub(super) const TOWS: DVec3 = DVec3::new(BEHIND.0, 0.7 + 0.5 * TRACTOR.1.y + PIN.y - HIGH, 0.0);
/// The chassis with its axle, kg and m, its middle's height and how far it and the axle are behind the pin.
const CHASSIS: (f64, DVec3) = (2_300.0, DVec3::new(3.6, 0.5, 1.2));
const HIGH: f64 = 1.1;
const BEHIND: (f64, f64) = (3.4, 4.4);
/// The tank, m, its middle over the chassis's and ahead of the axle; the liquid's density.
const TANK: DVec3 = DVec3::new(2.2, 1.15, 1.35);
const SITS: (f64, f64) = (0.95, 0.8);
const DENSE: f64 = 1_000.0;
/// The empty tank, polyethylene, kg.
const EMPTY: f64 = 130.0;
/// A wheel with its tyre, kg, and its inertia across and about its axle, kg·m².
const WHEEL: (f64, [f64; 3]) = (230.0, [45.0, 45.0, 80.0]);
/// How many boards show a stretch of ground, and how thick they are, m.
const BOARDS: u32 = 128;
const THICK: f64 = 0.1;
/// The carriage, kg, how far the boom is behind the axle, m, its nozzles' height, and the middle piece, kg and m.
const CARRIAGE: f64 = 60.0;
const BOOM: (f64, f64) = (1.7, 1.0);
const MIDDLE: (f64, DVec3) = (120.0, DVec3::new(0.5, 0.8, 2.4));

/// What is in `tank`, L.
pub(super) fn litres(tank: &Tank) -> f64 {
    1e3 * tank.payload().0.value() / DENSE
}

/// Has the vessel carry what `tank` holds, what ran out having left at the vessel's own speed.
pub(super) fn fills(world: &mut World, vessel: BodyId, tank: &Tank) -> bool {
    let (mass, centre, inertia) = tank.payload();
    let (Some(pose), Some((v, w))) = (world.pose(vessel), world.velocity(vessel)) else { return false };
    let at = v + w.cross(pose.rotation * centre);
    world.set_body_payload(vessel, Payload { mass, centre, inertia }, at)
}

/// A post in the ground at `at`.
pub(super) fn post(world: &mut World, at: DVec3) -> Option<BodyId> {
    let up = kn_math::DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let desc = BodyDesc::fixed(cylinder(0.05, 1.6), Material::WOOD, Pose::new(at + DVec3::Y * 0.8, up));
    world.add_body(&desc).ok()
}

/// A wheel at `at`, its rim's drum the shape it has for other things: the ground has its tyre.
fn wheel(world: &mut World, at: DVec3) -> Option<BodyId> {
    let shape = Shape::Cylinder { half_length: Meters::new(0.15), radius: Meters::new(0.65) };
    let (mass, [across, _, about]) = WHEEL;
    let inertia = [about, across, across].map(KilogramMetersSquared::new);
    let mass = MassProperties { mass: Kilograms::new(mass), inertia, volume: shape.volume() };
    let turn = kn_math::DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    let id = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, turn)).with_mass(mass)).ok()?;
    world.set_group(id, 1);
    Some(id)
}

/// Boards along both wheels' ways whose tops are `field` where it is not level, for the eye and for what falls on them: a tyre stands on the field itself.
pub(super) fn boards(world: &mut World, field: Field) -> Vec<BodyId> {
    let mut out = Vec::new();
    let high = |x: f64, right: bool| {
        field.under(DVec3::new(x, 0.0, if right { 1.0 } else { -1.0 })).map_or(0.0, |r| r.point.y)
    };
    for right in [false, true] {
        let z = if right { 0.5 * TRACK } else { -0.5 * TRACK };
        for k in 0..BOARDS {
            let x = |k: u32| field.from + f64::from(k) * LONG / f64::from(BOARDS);
            let (a, b) = (DVec3::new(x(k), high(x(k), right), z), DVec3::new(x(k + 1), high(x(k + 1), right), z));
            if a.y.max(b.y) < 1e-3 {
                continue;
            }
            let along = b - a;
            let turn = kn_math::DQuat::from_rotation_arc(DVec3::X, along.normalize());
            let middle = 0.5 * (a + b) - turn * DVec3::Y * (0.5 * THICK);
            let shape = Shape::cuboid(DVec3::new(along.length(), THICK, 0.8));
            out.extend(world.add_body(&BodyDesc::fixed(shape, Material::WOOD, Pose::new(middle, turn))).ok());
        }
    }
    out
}

/// The bodies of the sprayer with `litres` in its tank, its pin over the origin.
fn parts(world: &mut World, litres: f64) -> Option<Parts> {
    let level = |x: f64, y: f64| Pose::at(DVec3::new(x, y, 0.0));
    let hinge = |a: DVec3, b: DVec3, axis: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, a, b, axis);
    let (mass, size) = TRACTOR;
    let at = level(-PIN.x, 0.7 + 0.5 * size.y);
    let tractor = body(world, (mass, size), box_inertia(mass, size), at, 1)?;
    for (axis, turn) in [(DVec3::Y, false), (DVec3::Z, false), (DVec3::X, true), (DVec3::Y, true), (DVec3::Z, true)] {
        let (force, moment) = if turn { (DVec3::ZERO, axis) } else { (axis, DVec3::ZERO) };
        let side = RowSide::Body { body: tractor, force, point: at.position, moment };
        world.add_external_row(&[side], ExternalKind::Bounded { cap: 1.0e8, slope: 0.0, rate: 0.0 }).ok()?;
    }
    let ahead = RowSide::Body { body: tractor, force: DVec3::X, point: at.position, moment: DVec3::ZERO };
    let still = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
    let drives = world.add_external_row(&[ahead], still).ok()?;
    let pin = at.position + PIN;
    let middle = DVec3::new(pin.x - BEHIND.0, HIGH, 0.0);
    let chassis = body(world, CHASSIS, box_inertia(CHASSIS.0, CHASSIS.1), Pose::at(middle), 1)?;
    world.add_joint(tractor, chassis, &JointDesc::new(JointKind::Ball, PIN, pin - middle, DVec3::Y)).ok()?;
    let size = Generated::from(&Designation::parse("380/90R46 159D")?, None)?;
    let axle = DVec3::new(pin.x - BEHIND.1, size.free.value() - 0.03, 0.0);
    let mut tyres = Vec::with_capacity(2);
    for z in [-0.5 * TRACK, 0.5 * TRACK] {
        let at = axle + DVec3::Z * z;
        let wheel = wheel(world, at)?;
        let mut desc = hinge(at - middle, DVec3::ZERO, -DVec3::Z);
        let turn = world.pose(wheel)?.rotation;
        desc.frame_child = turn.inverse() * desc.frame_child;
        let hub = world.add_joint(chassis, wheel, &desc).ok()?;
        // About the drum's own axis, its shape's x.
        tyres.push(Tyre::new(world, (wheel, hub), DVec3::X, size, size.placard).ok()?);
    }
    let spec = TankSpec {
        shape: Vessel::Box,
        walls: 0,
        size: TANK,
        density: DENSE,
        baffles: 1,
        pickup: DVec3::new(0.0, -0.5 * TANK.y + 0.01, 0.0),
    };
    let mut tank = Tank::new(spec, CubicMeters::new(1e-3 * litres));
    tank.settle(DVec3::Y * G);
    let sits = DVec3::new(axle.x + SITS.1, middle.y + SITS.0, 0.0);
    let vessel = body(world, (EMPTY, TANK), box_inertia(EMPTY, TANK), Pose::at(sits), 1)?;
    world.add_joint(chassis, vessel, &JointDesc::new(JointKind::Fixed, sits - middle, DVec3::ZERO, DVec3::Y)).ok()?;
    let _ = fills(world, vessel, &tank);
    let hung = boom(world, (chassis, middle), axle.x - BOOM.0)?;
    let (pivot, centre, sides) = hung;
    let tyres = tyres.try_into().ok()?;
    let before = DVec3::ZERO;
    Some(Parts { tractor, drives, chassis, tyres, vessel, tank, before, pivot, centre, sides })
}

type Hung = ((JointId, ExternalRowId), BodyId, [Side; 2]);

/// What the whole boom of two sides of `trusses` weighs, kg.
fn weight(trusses: &[Truss]) -> f64 {
    MIDDLE.0 + 2.0 * (TIP.1 + trusses.iter().map(|t| t.mass * t.long).sum::<f64>())
}

/// The carriage on `chassis`, the pivot and the boom that hangs from it at `x`.
fn boom(world: &mut World, (chassis, middle): (BodyId, DVec3), x: f64) -> Option<Hung> {
    let free = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
    let line = DVec3::new(x, BOOM.1 + UNDER, 0.0);
    let pivot = line + DVec3::Y * PIVOT;
    let size = DVec3::new(0.2, 0.3, 0.8);
    let carriage = body(world, (CARRIAGE, size), box_inertia(CARRIAGE, size), Pose::at(pivot), 1)?;
    let limits = Some([Meters::new(-0.3), Meters::new(0.3)]);
    // Its spring is slack where the boom's weight then sets it down from.
    let up = (weight(&[INNER, INNER, OUTER, OUTER]) + CARRIAGE) * G / RIDES.0;
    let slides = JointDesc::new(JointKind::Slider { limits }, pivot - middle + DVec3::Y * up, DVec3::ZERO, DVec3::Y);
    let spring = Compliance {
        linear_stiffness: NewtonsPerMeter::new(RIDES.0),
        linear_damping: NewtonSecondsPerMeter::new(RIDES.1),
        ..Compliance::default()
    };
    world.add_joint(chassis, carriage, &slides.with_compliance(spring)).ok()?;
    let centre = body(world, MIDDLE, box_inertia(MIDDLE.0, MIDDLE.1), Pose::at(line), 1)?;
    let hangs = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, pivot - line, DVec3::X);
    let arm = weight(&[INNER, INNER, OUTER, OUTER]) * G * PIVOT;
    let centring = Compliance {
        angular_stiffness: NewtonMetersPerRadian::new(CENTRES * arm),
        angular_damping: NewtonMeterSecondsPerRadian::new(DAMPS),
        ..Compliance::default()
    };
    let hinge = world.add_joint(carriage, centre, &hangs.with_compliance(centring)).ok()?;
    let pin = world.add_external_row(&[RowSide::Joint { joint: hinge, j: DVec3::X }], free).ok()?;
    let half = 0.5 * MIDDLE.1.z;
    let mut side = |way| Side::new(world, (centre, half, way), &[INNER, INNER, OUTER, OUTER], (true, 1));
    let sides = [side(-1.0)?, side(1.0)?];
    Some(((hinge, pin), centre, sides))
}

impl Sprayer {
    /// The sprayer with `litres` in its tank, standing on level ground. `None` if a part cannot be built.
    #[must_use]
    pub fn new(litres: f64) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        // The ground for what drags or strikes on it; the tyres have the field.
        let slab = DVec3::new(4_000.0, 1.0, 4.0 * REACH);
        world.add_body(&BodyDesc::fixed(Shape::cuboid(slab), Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).ok()?;
        let parts = parts(&mut world, litres)?;
        Some(Self {
            world,
            parts,
            field: Field { lies: Lies::Level, from: 0.0 },
            boards: Vec::new(),
            laid: Laid::new(SPEED),
            pinned: false,
            spraying: false,
            stops: true,
            goes: 0.0,
            time: 0.0,
            reading: SprayerReading::default(),
        })
    }
}
