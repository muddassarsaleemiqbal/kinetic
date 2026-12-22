//! A deck crane on a ship (`air-water.md` §5.1): a tower slewing on the deck, a boom luffing on the tower, a winch on the tower
//! and its wire rope over the boom's head to a container, every part a body of the world's, so a 12,000 t hull carries 20 t
//! swinging on a rope from a boom of 8 t.
//!
//! Its electric motors slew, luff and hoist at their speeds within their torques, on what the ship's generators give;
//! without power their brakes hold.
//!
//! It is a generic 20 t crane of 20 m outreach: the masses, speeds and torques are estimates in the range of makers' ship's cranes.

use kn_math::{DQuat, DVec3, det};
use kn_physics::{
    Anchor, BodyDesc, BodyId, Drum, ExternalKind, ExternalRowId, Grip, JointDesc, JointId, JointKind, Material, Pose,
    RopeDesc, RopeId, RowSide, Sense, Shape, Sheave, World,
};
use kn_units::{KilogramsPerCubicMeter, KilogramsPerMeter, Meters, Newtons, Seconds};

use super::super::boat::GRAVITY;

/// The tower's size, m, and mass, kg.
const TOWER: (DVec3, f64) = (DVec3::new(2.4, 8.0, 2.4), 25_000.0);
/// The boom's size, m, and mass, kg, how high up the tower it is hinged, m, and how high it stands at rest, rad.
const BOOM: (DVec3, f64) = (DVec3::new(20.0, 1.0, 1.0), 8_000.0);
const HEEL: f64 = 7.0;
const RAISED: f64 = 0.85;
/// The winch's drum, its radius and width, m, and its place over the tower's foot.
const DRUM: (f64, f64, f64) = (0.4, 1.2, 9.0);
/// The sheave's radius at the boom's head, m.
const HEAD: f64 = 0.35;
/// The container's size, m, and mass, kg, and the rope out from the boom's head to it, m.
const CARGO: (DVec3, f64) = (DVec3::new(6.1, 2.6, 2.4), 20_000.0);
const HANGS: f64 = 10.0;
/// The rope: 36 mm, 58 % of its circle steel at 100 GPa (Feyrer, *Wire Ropes*, 2nd ed., 2015), as scene C's winches have it.
const ROPE: f64 = 0.036;
/// What the head's sheave takes of the rope's pull: about 2 % on roller bearings, as the friction round half a turn that takes it.
const SHEAVE: f64 = 0.006;
/// The slewing, luffing and hoisting motors' speeds at the joint, rad/s, and their greatest torques there, N·m: 0.8 rpm, 0.02 rad/s, and
/// 20 m a minute at the rope.
const MOTORS: [(f64, f64); 3] = [(0.084, 1.2e6), (0.02, 1.0e7), (0.83, 2.4e5)];
/// How much of the motors' electric power reaches the crane.
const EFFICIENCY: f64 = 0.7;

/// A crane.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Crane {
    cargo: BodyId,
    boom: BodyId,
    rope: RopeId,
    /// Its slewing, luffing and hoisting motors.
    motors: [ExternalRowId; 3],
    /// How far into its work it is, s.
    clock: f64,
}

/// What it is doing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Working {
    /// How far its rope hangs from the vertical, rad.
    pub swing: f64,
    /// Its rope's tension at the cargo, N.
    pub tension: f64,
}

impl Crane {
    /// A crane standing on `ship`'s deck at `foot` in the ship's own axes, its boom along the ship, `into` seconds into its work;
    /// `None` if the world refuses a part.
    pub fn stand(world: &mut World, ship: BodyId, foot: DVec3, into: f64) -> Option<Self> {
        let deck = world.pose(ship)?;
        let place = |at: DVec3, turn: DQuat| deck.compose(&Pose::new(foot + at, turn));
        let part = |world: &mut World, shape: Shape, mass: f64, at: DVec3, turn: DQuat| {
            let density = KilogramsPerCubicMeter::new(mass / shape.volume().value());
            world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, place(at, turn))).ok()
        };
        let still = DQuat::IDENTITY;
        let tower = part(world, Shape::cuboid(TOWER.0), TOWER.1, DVec3::Y * (0.5 * TOWER.0.y), still)?;
        let up = DQuat::from_rotation_z(RAISED);
        let heel = DVec3::new(0.5 * TOWER.0.x, HEEL, 0.0);
        let boom = part(world, Shape::cuboid(BOOM.0), BOOM.1, heel + up * DVec3::X * (0.5 * BOOM.0.x), up)?;
        // The drum along the ship's beam: a cylinder's own axis is x.
        let across = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        let barrel = Shape::Cylinder { half_length: Meters::new(0.5 * DRUM.1), radius: Meters::new(DRUM.0) };
        let drum = part(world, barrel, 1_000.0, DVec3::Y * DRUM.2, across)?;
        let head = heel + up * DVec3::new(BOOM.0.x, 0.0, 0.0);
        let hook = head + DVec3::new(HEAD + 0.5 * ROPE, -HANGS, 0.0);
        let cargo = part(world, Shape::cuboid(CARGO.0), CARGO.1, hook - DVec3::Y * (0.5 * CARGO.0.y), still)?;
        for (a, b) in [(drum, boom), (tower, cargo), (boom, cargo), (ship, boom), (ship, drum)] {
            world.ignore_contacts(a, b);
        }
        let slews = hinge(world, (ship, tower), place(DVec3::ZERO, still).position, deck.rotation * DVec3::Y)?;
        let luffs = hinge(world, (tower, boom), place(heel, still).position, deck.rotation * DVec3::Z)?;
        let winds = hinge(world, (tower, drum), place(DVec3::Y * DRUM.2, still).position, deck.rotation * DVec3::Z)?;
        let desc = RopeDesc {
            start: (
                drum,
                Anchor::Drum(Drum {
                    centre: DVec3::ZERO,
                    axis: DVec3::X,
                    radius: Meters::new(DRUM.0 + 0.5 * ROPE),
                    width: Meters::new(DRUM.1),
                    spooled: Meters::new(30.0),
                    sense: Sense::Negative,
                }),
            ),
            sheaves: vec![(
                boom,
                Sheave {
                    centre: DVec3::X * (0.5 * BOOM.0.x),
                    axis: DVec3::Z,
                    radius: Meters::new(HEAD + 0.5 * ROPE),
                    sense: Sense::Negative,
                    grip: Grip::Slides { friction: SHEAVE },
                    turns: 0,
                },
            )],
            end: (cargo, DVec3::Y * (0.5 * CARGO.0.y)),
            diameter: Meters::new(ROPE),
            mass: KilogramsPerMeter::new(steel() * Material::STEEL.density.value()),
            stiffness: Newtons::new(steel() * 1.0e11),
            retardation: Seconds::new(0.002),
            tension: Newtons::new(CARGO.1 * GRAVITY),
        };
        let rope = world.add_rope(&desc).ok()?;
        let mut motor = |joint: JointId, cap: f64| {
            let side = RowSide::Joint { joint, j: DVec3::X };
            world.add_external_row(&[side], ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }).ok()
        };
        let [slew, luff, hoist] = MOTORS.map(|(_, cap)| cap);
        let motors = [motor(slews, slew)?, motor(luffs, luff)?, motor(winds, hoist)?];
        Some(Self { cargo, boom, rope, motors, clock: into })
    }

    /// Works it for the coming step of `dt` seconds, or holds it on its brakes with no power; what it draws, W.
    pub fn work(&mut self, world: &mut World, powered: bool, dt: f64) -> f64 {
        let wants = if powered { asked(self.clock) } else { [0.0; 3] };
        if powered {
            self.clock += dt;
        }
        let mut power = 0.0;
        for ((row, want), (speed, cap)) in self.motors.into_iter().zip(wants).zip(MOTORS) {
            let rate = want * speed;
            world.set_external_row(row, ExternalKind::Bounded { cap, slope: 0.0, rate });
            power += det::max(world.external_row_force(row).unwrap_or(0.0) * rate, 0.0);
        }
        power / EFFICIENCY
    }

    /// What it is doing now.
    #[must_use]
    pub fn working(&self, world: &World) -> Option<Working> {
        let (boom, cargo) = (world.pose(self.boom)?, world.pose(self.cargo)?);
        let head = boom.transform_point(DVec3::X * (0.5 * BOOM.0.x));
        let hangs = head - cargo.transform_point(DVec3::Y * (0.5 * CARGO.0.y));
        let swing = det::atan2(det::hypot(hangs.x, hangs.z), hangs.y);
        Some(Working { swing, tension: world.rope_tension(self.rope, 1)?.value() })
    }
}

/// A rope's metal, m².
fn steel() -> f64 {
    0.58 * core::f64::consts::FRAC_PI_4 * ROPE * ROPE
}

/// What is asked of the slewing, luffing and hoisting motors `t` seconds into the work, of their full speeds: up, out over the side,
/// the boom down and up again, back, and down, once a minute.
fn asked(t: f64) -> [f64; 3] {
    let turn = 60.0_f64;
    match t.rem_euclid(turn) {
        t if t < 8.0 => [0.0, 0.0, 1.0],
        t if t < 26.0 => [1.0, 0.0, 0.0],
        t if t < 30.0 => [0.0, -1.0, 0.0],
        t if t < 34.0 => [0.0, 1.0, 0.0],
        t if t < 52.0 => [-1.0, 0.0, 0.0],
        _ => [0.0, 0.0, -1.0],
    }
}

/// A hinge between `(parent, child)` at world point `at` about world `axis`.
fn hinge(world: &mut World, (parent, child): (BodyId, BodyId), at: DVec3, axis: DVec3) -> Option<JointId> {
    let (p, c) = (world.pose(parent)?, world.pose(child)?);
    let frame = DQuat::from_rotation_arc(DVec3::X, axis);
    let mut desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = p.inverse().transform_point(at);
    desc.frame_parent = p.rotation.inverse() * frame;
    desc.anchor_child = c.inverse().transform_point(at);
    desc.frame_child = c.rotation.inverse() * frame;
    world.add_joint(parent, child, &desc).ok()
}
