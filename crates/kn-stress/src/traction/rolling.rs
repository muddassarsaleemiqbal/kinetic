//! A wheeled machine's running gear, shared by C1's pickups and T6's dump trucks: a body on four sprung trailing arms,
//! its front wheels on steered knuckles, its wheels on their generated tyres on the terrain's ground
//! (`kn_couple_traction::GroundTyre`), its brakes in its hubs.

use kn_couple_traction::{GroundTyre, Laid, Life};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyId, Compliance, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, Notes, Pose, RowSide,
    World,
};
use kn_terrain::Commit;
use kn_terrain_world::{GRAVITY, World as Ground};
use kn_tyre::size::{Designation, Generated};
use kn_units::{Kelvin, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, Pascals, SquareMeters};

use super::crawler::{body_moving, box_inertia};

/// How fast the steering takes up a miss in a knuckle's angle, 1/s, and its fastest turn, rad/s (a road vehicle's power
/// steering turns lock to lock in about a second and a half).
const STEERING: f64 = 10.0;
const SLEW: f64 = 1.0;
/// The brakes' share at each front wheel and each rear one: a 60/40 split front to rear, as proportioning gives for a
/// vehicle's weight moving forward as it slows (Gillespie, "Fundamentals of Vehicle Dynamics", SAE, 1992, ch. 3).
const FRONT_BRAKE: f64 = 0.3;
const REAR_BRAKE: f64 = 0.2;

/// The hole a lightning flash's arc leaves through a tyre's wall: 5 mm across, an estimate, since the reports of struck
/// vehicles say that tyres go down and not how wide the holes are.
const ARC_HOLE: SquareMeters = SquareMeters::new(core::f64::consts::PI * 2.5e-3 * 2.5e-3);

/// A running gear's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Make {
    /// The whole machine's mass, kg.
    pub mass: f64,
    /// Where the rear and the front axle stand along the body, m, and how far either side of its middle the wheels do.
    pub axles: [f64; 2],
    /// That half track.
    pub track: f64,
    /// The body's size, m, and how far from its centre up the arms' pivots stand, m.
    pub body: DVec3,
    /// Those pivots.
    pub pivot: f64,
    /// The tyres' size, and the pressure they run at, Pa (the size's own where `None`).
    pub size: &'static str,
    /// That pressure.
    pub pressure: Option<f64>,
    /// The unsprung parts' masses, kg: each wheel (its tyre and steel rim), each arm, each front knuckle with its hub and
    /// brake.
    pub wheel: f64,
    /// Each arm's.
    pub arm: f64,
    /// Each knuckle's.
    pub knuckle: f64,
    /// An arm's length from its pivot to its wheel's centre, m.
    pub length: f64,
    /// The suspension's ride frequency, Hz, and its damping ratio, carrying the sprung mass `sprung`, kg.
    pub ride: f64,
    /// That damping ratio.
    pub damping: f64,
    /// That sprung mass: the body's own, with the load the springs are chosen for.
    pub sprung: f64,
    /// The steering's torque at each knuckle, N·m.
    pub steer: f64,
}

impl Make {
    /// The body's own mass, kg: the whole less its unsprung parts.
    #[must_use]
    pub fn hull(&self) -> f64 {
        self.mass - 4.0 * (self.wheel + self.arm) - 2.0 * self.knuckle
    }

    /// An arm's spring at its pivot, N·m/rad and N·m·s/rad: a corner's wheel rate is `k = m (2πf)²` for the sprung mass
    /// `m` it carries and its damping `c = 2ζ√(k m)`; on an arm of length `L` they are `k L²` and `c L²` at its pivot.
    #[must_use]
    pub fn spring(&self) -> (f64, f64) {
        let m = 0.25 * self.sprung;
        let k = m * (core::f64::consts::TAU * self.ride) * (core::f64::consts::TAU * self.ride);
        let c = 2.0 * self.damping * libm::sqrt(k * m);
        (k * self.length * self.length, c * self.length * self.length)
    }

    /// The angle an arm stands down from level as built, unloaded, rad: the angle its spring turns through to carry its
    /// corner at rest with the arm level. About its pivot, the tyre's share of the weight (a quarter, the mass centre in
    /// the middle) at the arm's length, less what hangs below the spring (its wheel and knuckle there, the arm's own
    /// weight at half its length), over the spring's stiffness.
    #[must_use]
    pub fn droop(&self, front: bool) -> f64 {
        let hung = self.wheel + if front { self.knuckle } else { 0.0 };
        let torque = (0.25 * self.mass - hung - 0.5 * self.arm) * GRAVITY * self.length;
        torque / self.spring().0
    }

    /// The tyre's generated size.
    #[must_use]
    pub fn tyre(&self) -> Option<Generated> {
        Generated::from(&Designation::parse(self.size)?, None)
    }

    /// How high the body's centre stands over the ground on its tyres' free radius, its arms unloaded, m.
    #[must_use]
    pub fn height(&self) -> Option<f64> {
        Some(self.tyre()?.free.value() - self.pivot + self.length * libm::sin(self.droop(false)))
    }

    /// The wheelbase, m.
    #[must_use]
    pub fn base(&self) -> f64 {
        self.axles[1] - self.axles[0]
    }
}

/// A wheel: its body, its hub, where its centre stands in the body as built and its tyre's free radius.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Wheel {
    /// Its body.
    pub body: BodyId,
    /// Its hinge.
    pub hub: JointId,
    /// Its centre in the machine's body as built.
    pub place: DVec3,
    /// Its tyre's free radius, m.
    pub radius: f64,
}

impl Wheel {
    /// Its slip over the last step: `1 − V / (ω r)` for its centre's speed `V` along its heading (level, square to its
    /// axle) and its rim's speed `ω r` at its free radius (Wong 2008, ch. 2), positive where it spins faster than it
    /// goes; none where it hardly turns.
    #[must_use]
    pub fn slip(&self, world: &World) -> Option<f64> {
        let axle = world.pose(self.body)?.rotation * DVec3::Z;
        let (v, w) = world.velocity(self.body)?;
        let heading = DVec3::Y.cross(axle).normalize_or_zero();
        let rim = -w.dot(axle) * self.radius;
        (rim.abs() > 0.1).then(|| 1.0 - v.dot(heading) / rim)
    }
}

/// A machine's running gear.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Rolling {
    /// The machine's body.
    pub body: BodyId,
    /// Rear left, rear right, front left, front right: the arms' pivots, the tyres and the wheels.
    pub arms: Vec<JointId>,
    /// The tyres.
    pub tyres: Vec<GroundTyre>,
    /// The wheels.
    pub wheels: Vec<Wheel>,
    /// The knuckles' hinges and their steering rows, left then right.
    pub knuckles: [(JointId, ExternalRowId); 2],
    /// Where the whole machine's mass centre stands in its body as built, m.
    pub balance: DVec3,
    /// Whether it is far from the player, its tyres reading the ground once a wheel and pressing nothing into it
    /// (`GroundTyre::prepare_far`; `docs/design/lod-systems.md` §1).
    #[serde(default)]
    pub far: bool,
}

impl Rolling {
    /// The running gear of `make` with its body at `pose`, rolling ahead (`x`) at `speed`, m/s, in collision group `id`
    /// (its tyres numbered from `id * 100 + 1` on the terrain).
    #[must_use]
    pub fn new(world: &mut World, id: u32, make: &Make, (pose, speed): (Pose, f64)) -> Option<Self> {
        let tyre = make.tyre()?;
        let r = tyre.free.value();
        let rotation = pose.rotation;
        let at = |place: DVec3| Pose::new(pose.transform_point(place), rotation);
        let along = rotation * DVec3::X * speed;
        let going = (along, DVec3::ZERO);
        let turning = (along, rotation * DVec3::Z * (-speed / r));
        let hull = make.hull();
        let body = body_moving(world, (hull, make.body), box_inertia(hull, make.body), pose, id, going)?;
        let (k, c) = make.spring();
        let sprung = Compliance {
            angular_stiffness: NewtonMetersPerRadian::new(k),
            angular_damping: NewtonMeterSecondsPerRadian::new(c),
            ..Compliance::default()
        };
        let hinge = |parent: DVec3, child: DVec3, axis: DVec3| {
            JointDesc::new(JointKind::Hinge { limits: None }, parent, child, axis)
        };
        let (mut arms, mut tyres, mut wheels, mut knuckles) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let mut moment = DVec3::ZERO;
        let t = make.track;
        for (n, (front, side)) in (1u32..).zip([(false, -t), (false, t), (true, -t), (true, t)]) {
            let ax = if front { make.axles[1] } else { make.axles[0] };
            let droop = make.droop(front);
            let pivot = DVec3::new(ax + make.length * libm::cos(droop), make.pivot, side);
            let place = DVec3::new(ax, make.pivot - make.length * libm::sin(droop), side);
            let middle = 0.5 * (pivot + place);
            let size = DVec3::new(make.length, 0.08, 0.08);
            let arm = body_moving(world, (make.arm, size), box_inertia(make.arm, size), at(middle), id, going)?;
            let pin = hinge(pivot, pivot - middle, DVec3::Z).with_compliance(sprung);
            arms.push(world.add_joint(body, arm, &pin).ok()?);
            let spin = make.wheel * (0.8 * r) * (0.8 * r);
            let size = DVec3::new(2.0 * r, 2.0 * r, tyre.width.value());
            let rim = body_moving(world, (make.wheel, size), [0.5 * spin, 0.5 * spin, spin], at(place), id, turning)?;
            moment += middle * make.arm + place * make.wheel;
            let hub = if front {
                let turned = make.knuckle * 0.015;
                let knuckle = body_moving(world, (make.knuckle, DVec3::splat(0.2)), [turned; 3], at(place), id, going)?;
                moment += place * make.knuckle;
                let pin = world.add_joint(arm, knuckle, &hinge(place - middle, DVec3::ZERO, DVec3::Y)).ok()?;
                let turn = RowSide::Joint { joint: pin, j: DVec3::X };
                let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
                knuckles.push((pin, world.add_external_row(&[turn], held).ok()?));
                world.add_joint(knuckle, rim, &hinge(DVec3::ZERO, DVec3::ZERO, DVec3::Z)).ok()?
            } else {
                world.add_joint(arm, rim, &hinge(place - middle, DVec3::ZERO, DVec3::Z)).ok()?
            };
            let pressure = Pascals::new(make.pressure.unwrap_or(tyre.placard.value()));
            tyres.push(GroundTyre::new(world, (rim, hub, id * 100 + n), DVec3::Z, tyre, pressure).ok()?);
            wheels.push(Wheel { body: rim, hub, place, radius: r });
        }
        let knuckles = [*knuckles.first()?, *knuckles.get(1)?];
        Some(Self { body, arms, tyres, wheels, knuckles, balance: moment / make.mass, far: false })
    }

    /// The hubs, rear left, rear right, front left, front right.
    #[must_use]
    pub fn hubs(&self) -> Option<[JointId; 4]> {
        self.wheels.iter().map(|w| w.hub).collect::<Vec<_>>().try_into().ok()
    }

    /// Turns the knuckles toward the front axle's `angle`, each about the one centre (Ackermann's geometry), at the
    /// steering's rate; the tangent of the turn they stand at now, read back through their two angles and averaged,
    /// so that the wheels are driven for the turn the machine makes, not the one it steers toward. `None` where the
    /// world refused a row.
    pub fn steer(&self, world: &mut World, make: &Make, angle: f64) -> Option<f64> {
        let base = make.base();
        let tan = libm::tan(angle);
        let mut steered = 0.0;
        for ((joint, row), across) in self.knuckles.iter().zip([-make.track, make.track]) {
            let want = libm::atan(base * tan / (base + across * tan));
            let now = angle_of(world, *joint);
            let t = libm::tan(now);
            steered += 0.5 * base * t / (base - across * t);
            let rate = ((want - now) * STEERING).clamp(-SLEW, SLEW);
            let side = [RowSide::Joint { joint: *joint, j: DVec3::X }];
            let kind = ExternalKind::Bounded { cap: make.steer, slope: 0.0, rate };
            if !(world.set_external_row_sides(*row, &side) && world.set_external_row(*row, kind)) {
                return None;
            }
        }
        Some(steered)
    }

    /// Brakes `mass` kg at `by`, m/s², front to rear by the brakes' split.
    pub fn brake(&mut self, mass: f64, by: f64) {
        for (n, (wheel, tyre)) in self.wheels.iter().zip(&mut self.tyres).enumerate() {
            let share = if n >= 2 { FRONT_BRAKE } else { REAR_BRAKE };
            tyre.tyre_mut().set_brake(NewtonMeters::new(share * mass * by * wheel.radius));
        }
    }

    /// Phase 1: the tyres' rows set from the ground.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) {
        if self.far {
            self.tyres.iter_mut().for_each(|t| _ = t.prepare_far(world, ground));
        } else {
            let _ = GroundTyre::all_prepare(&mut self.tyres, world, ground);
        }
    }

    /// What [`Self::prepare`] sets, worked out without touching the world, beside other machines' (`GroundTyre::foresee`).
    #[must_use]
    pub fn foresee(&mut self, world: &World, ground: &Ground) -> Notes {
        if self.far { Notes::default() } else { GroundTyre::all_noted(&mut self.tyres, world, ground) }
    }

    /// The rest of its rows set, after what [`Self::foresee`] wrote down is on the world.
    pub fn set(&mut self, world: &mut World, ground: &Ground) {
        for tyre in &mut self.tyres {
            let _ = if self.far { tyre.prepare_far(world, ground) } else { tyre.prepare_left(world, ground) };
        }
    }

    /// [`Self::prepare`] with decks over the ground, such as a bridge's.
    pub fn prepare_over(&mut self, world: &mut World, ground: &Ground, decks: &Laid) {
        let _ = GroundTyre::all_prepare_over(&mut self.tyres, world, ground, decks);
    }

    /// Phase 3: the tyres' step finished, and their ruts as the terrain's commits.
    pub fn commits(&mut self, world: &World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(GroundTyre::all_after(&mut self.tyres, world, ground));
    }

    /// A flash goes over the steel body and jumps from one wheel's rim, the one `pick` names, through its tyre to the
    /// ground, and leaves the tyre holed. A tyre until then at one pressure for good has its own air from here on.
    /// Whether there was one to hole.
    pub fn holed(&mut self, make: &Make, pick: u64) -> bool {
        let count = u64::try_from(self.tyres.len()).unwrap_or(1).max(1);
        let Some(tyre) = usize::try_from(pick % count).ok().and_then(|n| self.tyres.get_mut(n)) else { return false };
        let Some(size) = make.tyre() else { return false };
        let tyre = tyre.tyre_mut();
        if tyre.life().is_none() {
            let pressure = make.pressure.map_or(size.placard, Pascals::new);
            tyre.live(Life::new(&size, pressure, Kelvin::STANDARD_AMBIENT));
        }
        tyre.life_mut().map(|life| life.puncture(ARC_HOLE)).is_some()
    }

    /// Each arm's angle up from where it was built, rad.
    #[must_use]
    pub fn arm_angles(&self, world: &World) -> Vec<f64> {
        self.arms.iter().map(|j| angle_of(world, *j)).collect()
    }
}

/// A hinge's angle, rad.
fn angle_of(world: &World, joint: JointId) -> f64 {
    match world.joint_motion(joint) {
        Some(JointMotion::Turning { angle, .. }) => angle.value(),
        _ => 0.0,
    }
}

/// A machine's pose with its body's centre `height` over the level ground at (`x`, `z`), heading `heading`.
#[must_use]
pub fn standing((x, z): (f64, f64), height: f64, heading: f64) -> Pose {
    Pose::new(DVec3::new(x, height, z), DQuat::from_rotation_y(heading))
}
