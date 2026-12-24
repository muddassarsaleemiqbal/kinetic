//! The digger's bodies and joints: a chassis on two tracks, the house on its slewing ring with the engine's crank in it,
//! and the arm: two boom rams, the stick's ram, and the bucket's ram working it through a rocker and a link. Every ram
//! is a barrel and a rod on their own pins, closing a loop with the arm it moves; so do the rocker and the link.
//!
//! The masses are estimates of the 20 t class, the arm's as its makers list its parts; together with the rams' steel
//! they come to 20 t.

use core::f64::consts::PI;

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, JointDesc, JointId, JointKind, Material, PlainBearing, Pose, World};
use kn_units::{Meters, Radians};

use super::geometry::{
    self as arm, BOOM, BOOM_RAM, BOOM_RANGE, BUCKET_RAM, BUCKET_RANGE, Point, ROCKER, STICK, STICK_RAM, STICK_RANGE,
    TEETH,
};
use crate::rig::{Rig, along, cuboid};
use crate::scenes::machine::{Act, pinned};
use crate::traction::crawler::{Spec, Undercarriage, body, body_moving, box_inertia};

/// The chassis between the tracks, its size and mass, m and kg.
pub const CHASSIS: DVec3 = DVec3::new(4.0, 0.7, 2.9);
const CHASSIS_MASS: f64 = 6000.0;
/// The house: engine, pumps, tanks, cab and counterweight; its middle from the slewing ring's.
const HOUSE: DVec3 = DVec3::new(3.6, 1.3, 2.7);
const HOUSE_MASS: f64 = 9400.0;
pub const HOUSE_AT: DVec3 = DVec3::new(-0.9, 0.75, 0.0);
/// The boom's foot pin from the slewing ring's middle.
pub const FOOT: DVec3 = DVec3::new(0.2, 0.7, 0.0);
/// The boom, the stick and the bucket, kg.
pub const BOOM_MASS: f64 = 1750.0;
pub const STICK_MASS: f64 = 950.0;
/// The bucket: T1's 1 m³ box and its pin and teeth in its own frame, whose `x` looks back at the machine.
pub const BUCKET_MASS: f64 = 800.0;
const TIP: [f64; 2] = [0.5, -0.3];
/// The rams, m: bore, rod, stroke, and their hoses' length from the valve bank.
const BOOM_SIZE: (f64, f64, f64, f64) = (0.120, 0.085, 1.285, 3.0);
const STICK_SIZE: (f64, f64, f64, f64) = (0.135, 0.095, 1.490, 6.0);
const BUCKET_SIZE: (f64, f64, f64, f64) = (0.115, 0.080, 1.120, 8.0);
/// The radii of its pins, m: the boom's foot, the stick's, the bucket's, the rocker's two and the link's in the bucket (estimates of
/// the class), and the coefficient of friction of a greased one (an estimate, `kn_wear::Bush`'s).
const PINS: [f64; 6] = [0.05, 0.045, 0.04, 0.035, 0.035, 0.04];
const GREASED: f64 = 0.1;
/// How far a ram's rod is out where its pins stand nearest over its joint's range, m.
pub(super) const SPARE: f64 = 0.03;
/// The crank, its flywheel and the pump, kg m², and the crank's mass, kg.
const CRANK: f64 = 3.0;
const CRANK_MASS: f64 = 120.0;
/// What the whole machine weighs, kg: the parts above, two sprockets, and the rams' and the linkage's steel.
pub const MASS: f64 = 20_000.0;

/// The digger's bodies.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bodies {
    /// The chassis, the house, the boom, the stick and the bucket.
    pub chassis: BodyId,
    /// The house.
    pub house: BodyId,
    /// The boom.
    pub boom: BodyId,
    /// The stick.
    pub stick: BodyId,
    /// The bucket.
    pub bucket: BodyId,
}

/// The digger's joints and rams, and the angles it was built at.
#[derive(Clone, Debug)]
pub struct Frame {
    /// Its bodies.
    pub bodies: Bodies,
    /// The slewing ring, the boom's foot, the stick's and the bucket's pins, in that order.
    pub joints: [JointId; 4],
    /// The pins that wear: the stick's, the bucket's, the rocker's on the stick and the link's on the rocker.
    pub(super) wears: [JointId; 4],
    /// The angles those joints read nought at.
    pub built: [f64; 4],
    /// The crank's hinge in the house.
    pub crank: JointId,
    /// The tracks' sprockets, once it stands on them: left (−z), right.
    pub sprockets: Vec<BodyId>,
    /// The bodies the boom carries, itself among them: the stick, the bucket, their rams and the linkage.
    pub carried: Vec<BodyId>,
    /// The rams: two on the boom, the stick's, the bucket's.
    pub(super) rams: Vec<Act>,
}

/// Where the bucket's box has its pin in its own frame.
pub(super) fn bucket_pin() -> DVec3 {
    DVec3::new(TIP[0] + TEETH[0], TIP[1] - TEETH[1], 0.0)
}

/// The bucket's pose for its floor turned by `curl` from level about the house's `z` at `turn`, its pin at `at`.
fn bucket_pose(turn: DQuat, curl: f64, at: DVec3) -> Pose {
    let rotation = turn * DQuat::from_rotation_z(curl) * DQuat::from_rotation_y(PI);
    Pose::new(at - rotation * bucket_pin(), rotation)
}

/// A digger in collision group `id` with its chassis at `pose`, looking along the chassis's `x`; its house slewed by
/// `slew`, its bucket level with its teeth `teeth` from the boom's foot in the arm's plane; its crank at `speed` rad/s.
pub fn frame(
    world: &mut World,
    (id, pose): (u32, Pose),
    (slew, teeth): (f64, Point),
    speed: f64,
    bucket: impl FnOnce(&mut World, Pose) -> Option<BodyId>,
) -> Option<Frame> {
    let chassis = body(world, (CHASSIS_MASS, CHASSIS), box_inertia(CHASSIS_MASS, CHASSIS), pose, id)?;
    let ring = pose.transform_point(DVec3::Y * (0.5 * CHASSIS.y));
    let turn = pose.rotation * DQuat::from_rotation_y(slew);
    let at = |p: DVec3| ring + turn * p;
    let house = body(world, (HOUSE_MASS, HOUSE), box_inertia(HOUSE_MASS, HOUSE), Pose::new(at(HOUSE_AT), turn), id)?;
    let foot = at(FOOT);
    let flat = |p: Point| foot + turn * DVec3::new(p[0], p[1], 0.0);
    let pin = arm::plus(teeth, [-TEETH[0], -TEETH[1]]);
    let [boom_at, stick_at] = arm::reach(pin);
    let bucket_at = arm::level() - boom_at - stick_at;
    let elbow = arm::turned([BOOM, 0.0], boom_at);
    let wrist = arm::pin([boom_at, stick_at]);
    let tilted = |a: f64| turn * DQuat::from_rotation_z(a);
    // Each a straight box along its pins' line; a gooseneck's middle stands above it, by 0.3 m.
    let size = DVec3::new(BOOM, 0.7, 0.5);
    let middle = arm::turned([0.5 * BOOM, 0.3], boom_at);
    let boom =
        body(world, (BOOM_MASS, size), box_inertia(BOOM_MASS, size), Pose::new(flat(middle), tilted(boom_at)), id)?;
    let size = DVec3::new(STICK + 0.7, 0.5, 0.4);
    let on_stick = |p: Point| arm::plus(elbow, arm::turned(p, boom_at + stick_at));
    let centre = Pose::new(flat(on_stick([0.5 * STICK - 0.35, 0.0])), tilted(boom_at + stick_at));
    let stick = body(world, (STICK_MASS, size), box_inertia(STICK_MASS, size), centre, id)?;
    let bucket = bucket(world, bucket_pose(turn, 0.0, flat(wrist)))?;
    world.set_group(bucket, id);
    let mut rig = Rig::new(world, id);
    let z = turn * DVec3::Z;
    let hinge = |[low, high]: [f64; 2], built: f64| JointKind::Hinge {
        limits: Some([Radians::new(low - built), Radians::new(high - built)]),
    };
    let ring = rig.joint(JointKind::Hinge { limits: None }, chassis, house, ring, turn * DVec3::Y)?;
    let boom_pin = rig.joint(hinge(BOOM_RANGE, boom_at), house, boom, foot, z)?;
    // These two have no stops but their rams' own ends: a pin worn loose has none.
    let stick_pin = rig.joint(JointKind::Hinge { limits: None }, boom, stick, flat(elbow), z)?;
    let bucket_pin = rig.joint(JointKind::Hinge { limits: None }, stick, bucket, flat(wrist), z)?;
    let mut rams = Vec::new();
    let [low, high] = BOOM_RAM;
    let shut = arm::boom_ram(BOOM_RANGE[0]) - SPARE;
    for side in [-0.45, 0.45] {
        let pins = (flat(low) + z * side, flat(arm::turned(high, boom_at)) + z * side, z);
        pinned(&mut rig, &mut rams, (house, boom), pins, BOOM_SIZE, arm::boom_ram(boom_at) - shut)?;
    }
    let before = rig.world.bodies().count();
    let [low, high] = STICK_RAM;
    let shut = arm::stick_ram(STICK_RANGE[1]) - SPARE;
    let pins = (flat(arm::turned(low, boom_at)), flat(on_stick(high)), z);
    pinned(&mut rig, &mut rams, (boom, stick), pins, STICK_SIZE, arm::stick_ram(stick_at) - shut)?;
    let (ear, end) = arm::rocker(bucket_at);
    let steel = Material::STEEL;
    let (pivot, end, ear) = (flat(on_stick(ROCKER)), flat(on_stick(end)), flat(on_stick(ear)));
    let mut bar = |a: DVec3, b: DVec3, wide: f64| {
        rig.part(cuboid((b - a).length(), 0.08, wide), steel, (a + b) * 0.5, along(b - a))
    };
    let (rocker, link) = (bar(pivot, end, 0.08)?, bar(end, ear, 0.12)?);
    let rocks = [
        rig.joint(JointKind::Hinge { limits: None }, stick, rocker, pivot, z)?,
        rig.joint(JointKind::Hinge { limits: None }, rocker, link, end, z)?,
        rig.joint(JointKind::Ball, link, bucket, ear, z)?,
    ];
    for (pin, radius) in [boom_pin, stick_pin, bucket_pin].into_iter().chain(rocks).zip(PINS) {
        rig.world.set_joint_bearing(pin, Some(PlainBearing { radius: Meters::new(radius), friction: GREASED }));
    }
    let shut = arm::bucket_ram(BUCKET_RANGE[1]) - SPARE;
    let pins = (flat(on_stick(BUCKET_RAM)), end, z);
    pinned(&mut rig, &mut rams, (stick, rocker), pins, BUCKET_SIZE, arm::bucket_ram(bucket_at) - shut)?;
    let carried = [boom, stick, bucket].into_iter().chain(rig.world.bodies().skip(before)).collect();
    let crank = crank(rig.world, (house, id), speed)?;
    Some(Frame {
        bodies: Bodies { chassis, house, boom, stick, bucket },
        joints: [ring, boom_pin, stick_pin, bucket_pin],
        wears: [stick_pin, bucket_pin, rocks[0], rocks[1]],
        built: [slew, boom_at, stick_at, bucket_at],
        crank,
        sprockets: Vec::new(),
        carried,
        rams,
    })
}

/// The engine's crank with its flywheel and pump, across the house at its rear, turning at `speed` rad/s.
fn crank(world: &mut World, (house, id): (BodyId, u32), speed: f64) -> Option<JointId> {
    let pose = world.pose(house)?;
    let local = DVec3::new(-0.6, 0.0, 0.0);
    let at = Pose::new(pose.transform_point(local), pose.rotation);
    let inertia = [0.6 * CRANK, 0.6 * CRANK, CRANK];
    let spin = pose.rotation * DVec3::Z * speed;
    let crank = body_moving(world, (CRANK_MASS, DVec3::splat(0.3)), inertia, at, id, (DVec3::ZERO, spin))?;
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, local, DVec3::ZERO, DVec3::Z);
    world.add_joint(house, crank, &hinge).ok()
}

/// The digger's tracks (`crate::traction::excavator`'s: nine stations a side) under its chassis.
pub fn tracks(world: &mut World, (chassis, pose): (BodyId, Pose), spec: Spec, id: u32) -> Option<Undercarriage> {
    let weight = MASS * world.settings().gravity.length();
    Undercarriage::new(world, (chassis, pose, CHASSIS.y), (spec, weight), id)
}
