//! The loader's bodies and joints. Its rear frame has the engine, the cab and the counterweight, and an axle that swings about a pin along it; its
//! front frame has the other axle, the arms and the Z-bar; two rams beside the pin between them steer it.
//!
//! The masses are estimates of the 16 t class. Places are given with the machine straight, from the ground under its front axle: `x` ahead,
//! `y` up, `z` to the right.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, JointId, JointKind, PlainBearing, Pose, World};
use kn_tyre::size::{Designation, Generated};
use kn_units::{Meters, Radians};

use super::geometry::{ARM, ARM_RANGE, Bars, LEVEL, LIFT_RAM, PIN, TILT_RAM, TILT_RANGE, bars, lift_ram};
use crate::machines::digger::geometry::{Point, turned};
use crate::rig::Rig;
use crate::scenes::machine::{Act, pinned};
use crate::traction::crawler::{body, body_moving, box_inertia};

/// Its tyres, and the pressure they run at with a load in the bucket, Pa.
pub const TYRE: &str = "23.5R25 **";
pub const PRESSURE: f64 = 4.5e5;
/// Half the track, and how far behind the front axle the pin between the frames and the rear axle stand, m.
pub const TRACK: f64 = 1.0;
pub const PIVOT: f64 = 1.55;
pub const BASE: f64 = 2.0 * PIVOT;
/// How far it folds either way: 40°.
pub const FOLD: f64 = 0.698;
/// The arms' pin from the front axle, m along.
pub const TOWER: f64 = -0.60;

/// A part: its mass, kg, its size, and its middle, m.
type Block = (f64, DVec3, DVec3);
/// The rear frame with all that stands on it, its counterweight behind the axle; and the front frame with its axle.
pub const REAR: Block = (8_000.0, DVec3::new(3.6, 1.5, 1.3), DVec3::new(-3.78, 1.35, 0.0));
pub const FRONT: Block = (2_600.0, DVec3::new(1.7, 1.2, 0.9), DVec3::new(-0.30, 1.05, 0.0));
/// The rear axle, kg and m, and how far it swings either way: 12°.
pub const AXLE: (f64, DVec3) = (900.0, DVec3::new(0.35, 0.35, 1.3));
const SWING: f64 = 0.21;
/// A wheel with its tyre, kg.
pub const WHEEL: f64 = 520.0;
/// The arms, kg, and their size; the crank and the link of the Z-bar.
pub const ARMS: (f64, DVec3) = (1_150.0, DVec3::new(ARM, 0.4, 1.4));
const BELL: (f64, DVec3) = (250.0, DVec3::new(1.75, 0.22, 0.16));
const ROD: (f64, DVec3) = (60.0, DVec3::new(0.74, 0.12, 0.12));
/// Those two together, kg.
pub const ZBAR: f64 = BELL.0 + ROD.0;
/// The bucket, kg, its size inside, m, and the arms' pin in it from its middle.
pub const BUCKET_MASS: f64 = 1_350.0;
pub const BUCKET: DVec3 = DVec3::new(1.15, 0.95, 2.7);
pub const BUCKET_PIN: DVec3 = DVec3::new(-0.50, -0.20, 0.0);
/// The rams, m: bore, rod, stroke, and their hoses. Two lift, one tilts, two steer.
const LIFT: (f64, f64, f64, f64) = (0.115, 0.075, 1.02, 3.0);
const TILT: (f64, f64, f64, f64) = (0.150, 0.085, 0.436, 4.0);
const STEER: (f64, f64, f64, f64) = (0.085, 0.050, 0.60, 2.0);
/// The rams' lengths shut, m.
const SHUT: [f64; 3] = [1.34, 1.40, 0.72];
/// The steering rams' pins either side: on the rear frame and on the front one from the pin between them, and their height, m.
const STEER_AT: ([f64; 2], [f64; 2], f64) = ([-0.75, 0.38], [0.33, 0.42], 0.80);
/// The radii of the arms' and the Z-bar's pins, m, and a greased one's friction (the digger's).
const PINS: [f64; 5] = [0.05, 0.045, 0.045, 0.04, 0.04];
const GREASED: f64 = 0.1;
/// The steering wheel: where it stands, its mass, kg, and its inertia about its shaft, kg m² (estimates).
const HELM: (DVec3, f64, f64) = (DVec3::new(-2.2, 2.3, 0.0), 2.5, 0.06);

/// The loader's bodies.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bodies {
    /// The rear frame, the front one, the rear axle, the arms, the crank of the Z-bar, its link, and the bucket.
    pub rear: BodyId,
    /// The front frame.
    pub front: BodyId,
    /// The rear axle.
    pub axle: BodyId,
    /// The arms.
    pub arms: BodyId,
    /// The crank.
    pub crank: BodyId,
    /// The link.
    pub link: BodyId,
    /// The bucket.
    pub bucket: BodyId,
    /// The wheels: rear left, rear right, front left, front right.
    pub wheels: [BodyId; 4],
    /// The steering wheel.
    pub helm: BodyId,
}

/// The loader's joints and rams.
#[derive(Clone, Debug)]
pub struct Frame {
    /// Its bodies.
    pub bodies: Bodies,
    /// The pin between its frames, turning left positive, the rear axle's, the arms' and the bucket's.
    pub fold: JointId,
    /// The rear axle's pin.
    pub swing: JointId,
    /// The arms' pin, which reads nought at `built`.
    pub lift: JointId,
    /// The bucket's pin on the arms.
    pub wrist: JointId,
    /// The steering wheel's shaft, turning left positive.
    pub helm: JointId,
    /// The wheels' hinges, as [`Bodies::wheels`].
    pub hubs: [JointId; 4],
    /// The arms' angle as built.
    pub built: f64,
    /// The rams: two that lift, one that tilts, the left and the right one that steer.
    pub(super) rams: Vec<Act>,
}

/// Its tyre's size.
#[must_use]
pub fn tyre() -> Option<Generated> {
    Generated::from(&Designation::parse(TYRE)?, None)
}

/// Where the arms' plane point `p` lies.
fn flat([x, y]: Point) -> DVec3 {
    DVec3::new(TOWER + x, PIN + y, 0.0)
}

/// A loader in collision group `id` standing straight with the ground under its front axle at `place`, its arms at `arm` and its bucket level.
pub fn frame(world: &mut World, (id, place): (u32, Pose), arm: f64) -> Option<Frame> {
    let turn = place.rotation;
    let at = |p: DVec3| Pose::new(place.transform_point(p), turn);
    let r = tyre()?.free.value();
    let mut solid = |(mass, size, middle): Block| body(world, (mass, size), box_inertia(mass, size), at(middle), id);
    let (rear, front) = (solid(REAR)?, solid(FRONT)?);
    let axle = solid((AXLE.0, AXLE.1, DVec3::new(-BASE, r, 0.0)))?;
    // The arms and the Z-bar as they lie with the bucket level.
    let ram = level(arm)?;
    let lie = bars(arm, ram)?;
    let Bars { crank: [middle, upper, lower], ear, pin, .. } = lie;
    let tilted = |p: Point, a: f64| Pose::new(place.transform_point(flat(p)), turn * DQuat::from_rotation_z(a));
    let placed = |world: &mut World, (mass, size): (f64, DVec3), pose: Pose| {
        body(world, (mass, size), box_inertia(mass, size), pose, id)
    };
    let arms = placed(world, ARMS, tilted(turned([0.5 * ARM, 0.0], arm), arm))?;
    let half = |a: Point, b: Point| [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
    let way = |a: Point, b: Point| libm::atan2(b[1] - a[1], b[0] - a[0]);
    let bell = placed(world, BELL, tilted(half(upper, lower), way(lower, upper)))?;
    let link = placed(world, ROD, tilted(half(lower, ear), way(lower, ear)))?;
    let bucket = placed(world, (BUCKET_MASS, BUCKET), Pose::new(place.transform_point(flat(pin) - BUCKET_PIN), turn))?;
    let (up, across) = (turn * DVec3::Y, turn * DVec3::Z);
    let world_at = |p: DVec3| place.transform_point(p);
    let mut wheels = Vec::new();
    for (x, z) in [(-BASE, -TRACK), (-BASE, TRACK), (0.0, -TRACK), (0.0, TRACK)] {
        let spin = WHEEL * (0.75 * r) * (0.75 * r);
        let size = DVec3::new(2.0 * r, 2.0 * r, 0.6);
        let inertia = [0.55 * spin, 0.55 * spin, spin];
        let still = (DVec3::ZERO, DVec3::ZERO);
        wheels.push(body_moving(world, (WHEEL, size), inertia, at(DVec3::new(x, r, z)), id, still)?);
    }
    let helm = {
        let (place, mass, spin) = HELM;
        body(world, (mass, DVec3::new(0.4, 0.05, 0.4)), [0.6 * spin, spin, 0.6 * spin], at(place), id)?
    };
    let mut rig = Rig::new(world, id);
    let hinge = |low: f64, high: f64| JointKind::Hinge { limits: Some([Radians::new(low), Radians::new(high)]) };
    let free = JointKind::Hinge { limits: None };
    let pivot = DVec3::new(-PIVOT, 0.95, 0.0);
    let fold = rig.joint(hinge(-FOLD, FOLD), rear, front, world_at(pivot), up)?;
    let swing = rig.joint(hinge(-SWING, SWING), rear, axle, world_at(DVec3::new(-BASE, r, 0.0)), turn * DVec3::X)?;
    let mut hubs = Vec::new();
    for (k, &wheel) in wheels.iter().enumerate() {
        let centre = rig.world.pose(wheel)?.position;
        hubs.push(rig.joint(free, if k < 2 { axle } else { front }, wheel, centre, across)?);
    }
    let lift =
        rig.joint(hinge(ARM_RANGE[0] - arm, ARM_RANGE[1] - arm), front, arms, world_at(flat([0.0, 0.0])), across)?;
    // The bucket turns on the arms as far as its stops let it, about the world as the arms go.
    let bounds = hinge(TILT_RANGE[0] - ARM_RANGE[1] + arm, TILT_RANGE[1] - ARM_RANGE[0] + arm);
    let wrist = rig.joint(bounds, arms, bucket, world_at(flat(pin)), across)?;
    let bars = [
        rig.joint(free, arms, bell, world_at(flat(middle)), across)?,
        rig.joint(free, bell, link, world_at(flat(lower)), across)?,
        rig.joint(JointKind::Ball, link, bucket, world_at(flat(ear)), across)?,
    ];
    for (joint, radius) in [lift, wrist].into_iter().chain(bars).zip(PINS) {
        rig.world.set_joint_bearing(joint, Some(PlainBearing { radius: Meters::new(radius), friction: GREASED }));
    }
    let mut rams = Vec::new();
    let [low, high] = LIFT_RAM;
    for side in [-0.6, 0.6] {
        let out = across * side;
        let pins = (world_at(flat(low)) + out, world_at(flat(turned(high, arm))) + out, across);
        pinned(&mut rig, &mut rams, (front, arms), pins, LIFT, lift_ram(arm) - SHUT[0])?;
    }
    let pins = (world_at(flat(TILT_RAM)), world_at(flat(upper)), across);
    pinned(&mut rig, &mut rams, (front, bell), pins, TILT, ram - SHUT[1])?;
    let ([back, inner], [ahead, outer], height) = STEER_AT;
    for side in [-1.0, 1.0] {
        let near = |x: f64, z: f64| world_at(DVec3::new(x - PIVOT, height, side * z));
        let (p, q) = (near(back, inner), near(ahead, outer));
        pinned(&mut rig, &mut rams, (rear, front), (p, q, up), STEER, (q - p).length() - SHUT[2])?;
    }
    let helm = (rig.joint(free, rear, helm, world_at(HELM.0), up)?, helm);
    let bodies =
        Bodies { rear, front, axle, arms, crank: bell, link, bucket, wheels: wheels.try_into().ok()?, helm: helm.1 };
    let hubs = hubs.try_into().ok()?;
    Some(Frame { bodies, fold, swing, lift, wrist, helm: helm.0, hubs, built: arm, rams })
}

/// The tilt ram's length that has the bucket level with the arms at `arm`, by halving about [`LEVEL`].
#[must_use]
pub fn level(arm: f64) -> Option<f64> {
    let (mut low, mut high) = (LEVEL - 0.05, LEVEL + 0.05);
    for _ in 0..40 {
        let middle = 0.5 * (low + high);
        if bars(arm, middle)?.tilt < 0.0 {
            low = middle;
        } else {
            high = middle;
        }
    }
    Some(0.5 * (low + high))
}
