//! One pickup: its body, its four sprung trailing arms, its steered knuckles, its wheels on their tyres with their
//! brakes, and its work as a machine on the terrain's site.

use std::sync::Arc;
use std::time::Instant;

use kn_couple_traction::{GroundTyre, Life};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyId, Compliance, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, Pose, RowSide, World,
};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{GRAVITY, World as Ground};
use kn_tyre::size::{Designation, Generated};
use kn_units::{Coulombs, Kelvin, Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Pascals, SquareMeters};

use super::drive::Phase;
use super::scene::{Gauge, Reading};
use crate::Hasher;
use crate::machines::powertrain::{Gears, Powertrain, loaded, saved};
use crate::save::part;
use crate::terrain::Machine;
use crate::terrain::mud::{Lane, SPEED};
use crate::traction::crawler::{body_moving, box_inertia};

/// The whole pickup's mass, kg: a full-size 4×4 pickup's kerb weight with its driver.
pub(super) const MASS: f64 = 2_200.0;
/// Where the axles stand along the body, m (a 3.1 m wheelbase), and how far either side of its middle the wheels
/// stand (a 1.6 m track).
pub(super) const AXLES: [f64; 2] = [-1.55, 1.55];
pub(super) const TRACK: f64 = 0.8;
/// The body: its size, m (a pickup's, less its wheels), and how far below its centre the arms' pivots stand, m.
pub(crate) const BODY: DVec3 = DVec3::new(4.6, 0.9, 1.8);
const PIVOT: f64 = -0.3;
/// The tyre, a light truck's on a full-size pickup.
const SIZE: &str = "LT265/75R16 123S";
/// The hole a lightning flash's arc leaves through a tyre's wall: 5 mm across, an estimate, since the reports of struck
/// vehicles say that tyres go down and not how wide the holes are.
const ARC_HOLE: SquareMeters = SquareMeters::new(core::f64::consts::PI * 2.5e-3 * 2.5e-3);
/// The unsprung parts' masses, kg: each wheel (its tyre and steel rim), each arm, each front knuckle with its hub and
/// brake.
const WHEEL: f64 = 45.0;
const ARM: f64 = 15.0;
const KNUCKLE: f64 = 20.0;
/// An arm's length from its pivot to its wheel's centre, m.
const LENGTH: f64 = 0.5;
/// The suspension's ride frequency, Hz, and its damping ratio: within the 1–1.5 Hz and 0.2–0.4 that Gillespie gives for
/// road vehicles' ride ("Fundamentals of Vehicle Dynamics", SAE, 1992, ch. 5). A corner's wheel rate is `k = m (2πf)²`
/// for the sprung mass `m` it carries and its damping `c = 2ζ√(k m)`; on an arm of length `L` they are `k L²` and
/// `c L²` at its pivot.
const RIDE: f64 = 1.3;
const DAMPING: f64 = 0.3;

/// The body's own mass, kg: the whole less its unsprung parts.
pub(super) fn sprung() -> f64 {
    MASS - 4.0 * (WHEEL + ARM) - 2.0 * KNUCKLE
}

/// An arm's spring at its pivot, N·m/rad and N·m·s/rad.
pub(super) fn spring() -> (f64, f64) {
    let m = 0.25 * sprung();
    let k = m * (core::f64::consts::TAU * RIDE) * (core::f64::consts::TAU * RIDE);
    let c = 2.0 * DAMPING * libm::sqrt(k * m);
    (k * LENGTH * LENGTH, c * LENGTH * LENGTH)
}

/// The angle an arm stands down from level as built, unloaded, rad: the angle its spring turns through to carry its
/// corner at rest with the arm level. About its pivot, the tyre's share of the weight (a quarter, the mass centre in
/// the middle) at the arm's length, less what hangs below the spring (its wheel and knuckle there, the arm's own
/// weight at half its length), over the spring's stiffness.
pub(super) fn droop(front: bool) -> f64 {
    let hung = WHEEL + if front { KNUCKLE } else { 0.0 };
    let torque = (0.25 * MASS - hung - 0.5 * ARM) * GRAVITY * LENGTH;
    torque / spring().0
}

/// A wheel: its body, its hub, where its centre stands in the body as built and its tyre's free radius.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Wheel {
    pub(super) body: BodyId,
    pub(super) hub: JointId,
    pub(super) place: DVec3,
    pub(super) radius: f64,
}

impl Wheel {
    /// Its slip over the last step: `1 − V / (ω r)` for its centre's speed `V` along its heading (level, square to its
    /// axle) and its rim's speed `ω r` at its free radius (Wong 2008, ch. 2), positive where it spins faster than it
    /// goes; none where it hardly turns.
    fn slip(&self, world: &World) -> Option<f64> {
        let axle = world.pose(self.body)?.rotation * DVec3::Z;
        let (v, w) = world.velocity(self.body)?;
        let heading = DVec3::Y.cross(axle).normalize_or_zero();
        let rim = -w.dot(axle) * self.radius;
        (rim.abs() > 0.1).then(|| 1.0 - v.dot(heading) / rim)
    }
}

/// A pickup.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Pickup {
    pub(super) lane: Lane,
    pub(super) body: BodyId,
    /// Rear left, rear right, front left, front right: the arms' pivots, the tyres and the wheels.
    pub(super) arms: Vec<JointId>,
    pub(super) tyres: Vec<GroundTyre>,
    pub(super) wheels: Vec<Wheel>,
    /// The knuckles' hinges and their steering rows, left then right.
    pub(super) knuckles: [(JointId, ExternalRowId); 2],
    /// The crane that holds it while it is let down, and where the whole pickup's mass centre stands in its body as
    /// built, m, where the crane lifts it.
    pub(super) crane: ExternalRowId,
    pub(super) balance: DVec3,
    /// How far round its lane it should be, m, the time since it set off, s, and what its driver is doing.
    pub(super) s: f64,
    pub(super) time: f64,
    pub(super) phase: Phase,
    /// Its engine and driveline, saved on their own; where it has none, a stiff motor in each hub drives it.
    #[serde(skip)]
    pub(super) power: Option<Powertrain>,
    #[serde(skip)]
    pub(super) gauge: Arc<Gauge>,
}

/// The tyre's generated size.
pub(super) fn size() -> Option<Generated> {
    Generated::from(&Designation::parse(SIZE)?, None)
}

impl Pickup {
    /// The pickup numbered `id` `s` metres round `lane`, rolling at its speed on its tyres' free radius, unloaded, over
    /// level ground at height zero, its readings on `gauge`.
    pub(crate) fn new(world: &mut World, id: u32, (lane, s): (Lane, f64), gauge: Arc<Gauge>) -> Option<Self> {
        let tyre = size()?;
        let r = tyre.free.value();
        let (x, z, heading, _) = lane.at(s);
        let rotation = DQuat::from_rotation_y(heading);
        let low = PIVOT - LENGTH * libm::sin(droop(false));
        let pose = Pose::new(DVec3::new(x, r - low, z), rotation);
        let at = |place: DVec3| Pose::new(pose.transform_point(place), rotation);
        let along = rotation * DVec3::X * SPEED;
        let going = (along, DVec3::ZERO);
        let turning = (along, rotation * DVec3::Z * (-SPEED / r));
        let frame = body_moving(world, (sprung(), BODY), box_inertia(sprung(), BODY), pose, id, going)?;
        let (k, c) = spring();
        let sprung_arm = Compliance {
            angular_stiffness: NewtonMetersPerRadian::new(k),
            angular_damping: NewtonMeterSecondsPerRadian::new(c),
            ..Compliance::default()
        };
        let hinge = |parent: DVec3, child: DVec3, axis: DVec3| {
            JointDesc::new(JointKind::Hinge { limits: None }, parent, child, axis)
        };
        let (mut arms, mut tyres, mut wheels, mut knuckles) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let mut moment = DVec3::ZERO;
        for (n, (front, side)) in (1u32..).zip([(false, -TRACK), (false, TRACK), (true, -TRACK), (true, TRACK)]) {
            let ax = if front { AXLES[1] } else { AXLES[0] };
            let droop = droop(front);
            let pivot = DVec3::new(ax + LENGTH * libm::cos(droop), PIVOT, side);
            let place = DVec3::new(ax, PIVOT - LENGTH * libm::sin(droop), side);
            let middle = 0.5 * (pivot + place);
            let arm_size = DVec3::new(LENGTH, 0.08, 0.08);
            let arm = body_moving(world, (ARM, arm_size), box_inertia(ARM, arm_size), at(middle), id, going)?;
            arms.push(
                world
                    .add_joint(frame, arm, &hinge(pivot, pivot - middle, DVec3::Z).with_compliance(sprung_arm))
                    .ok()?,
            );
            let spin = WHEEL * (0.8 * r) * (0.8 * r);
            let wheel_size = DVec3::new(2.0 * r, 2.0 * r, tyre.width.value());
            let rim = body_moving(world, (WHEEL, wheel_size), [0.5 * spin, 0.5 * spin, spin], at(place), id, turning)?;
            moment += middle * ARM + place * WHEEL;
            let hub = if front {
                let knuckle = body_moving(world, (KNUCKLE, DVec3::splat(0.2)), [0.3; 3], at(place), id, going)?;
                moment += place * KNUCKLE;
                let pin = world.add_joint(arm, knuckle, &hinge(place - middle, DVec3::ZERO, DVec3::Y)).ok()?;
                let turn = RowSide::Joint { joint: pin, j: DVec3::X };
                let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
                knuckles.push((pin, world.add_external_row(&[turn], held).ok()?));
                world.add_joint(knuckle, rim, &hinge(DVec3::ZERO, DVec3::ZERO, DVec3::Z)).ok()?
            } else {
                world.add_joint(arm, rim, &hinge(place - middle, DVec3::ZERO, DVec3::Z)).ok()?
            };
            let pressure = Pascals::new(tyre.placard.value());
            tyres.push(GroundTyre::new(world, (rim, hub, id * 100 + n), DVec3::Z, tyre, pressure).ok()?);
            wheels.push(Wheel { body: rim, hub, place, radius: r });
        }
        let lift = [RowSide::Body { body: frame, force: DVec3::Y, point: pose.position, moment: DVec3::ZERO }];
        let crane = world.add_external_row(&lift, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()?;
        let knuckles = [*knuckles.first()?, *knuckles.get(1)?];
        Some(Self {
            lane,
            body: frame,
            arms,
            tyres,
            wheels,
            knuckles,
            crane,
            balance: moment / MASS,
            s,
            time: 0.0,
            phase: Phase::default(),
            power: None,
            gauge,
        })
    }

    /// The same pickup driven by its own engine through a converter, a box and a part-time 4×4's transfer case, its
    /// axles 4.1 to 1, geared to turn the engine at about 1,800 rpm at its speed: a pickup in the mud in its low gears.
    pub(crate) fn powered(self, world: &mut World, group: u32) -> Option<Self> {
        let hubs: Vec<JointId> = self.wheels.iter().map(|w| w.hub).collect();
        let r = self.wheels.first()?.radius;
        let gears = Gears { gear: (2, 1), finals: [4.1; 2], radii: [r; 2], locked: false };
        let power = Powertrain::new(world, (self.body, group), hubs.try_into().ok()?, gears, SPEED)?;
        Some(Self { power: Some(power), ..self })
    }

    /// Its body.
    pub(crate) const fn chassis(&self) -> BodyId {
        self.body
    }

    /// Each arm's angle up from where it was built, rad.
    fn arm_angles(&self, world: &World) -> Vec<f64> {
        let angle = |j: &JointId| match world.joint_motion(*j) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => 0.0,
        };
        self.arms.iter().map(angle).collect()
    }

    /// What it shows after a step.
    fn reading(&self, world: &World) -> Reading {
        let pose = world.pose(self.body).unwrap_or(Pose::IDENTITY);
        let ahead = pose.rotation * DVec3::X;
        let (v, _) = world.velocity(self.body).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let mut r = Reading {
            at: pose.position,
            speed: v.dot(ahead),
            phase: self.phase,
            s: self.s,
            arms: self.arm_angles(world),
            power: self.power.as_ref().map(|p| p.read(world)),
            ..Reading::default()
        };
        for (tyre, wheel) in self.tyres.iter().zip(&self.wheels) {
            let t = tyre.tyre();
            r.thrust.push(t.force()[0].value());
            r.loads.push(t.load().value());
            r.resist.push(tyre.compaction(world).map_or(0.0, |c| c.value()));
            r.sinkage.push(tyre.sinkage().value());
            r.slip.push(wheel.slip(world).unwrap_or(0.0));
            r.soft.push(tyre.found().is_some_and(|f| f.bedrock_clearance.value() > 0.0));
        }
        r
    }
}

impl Machine for Pickup {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let _ = self.drive(world);
        let start = Instant::now();
        for tyre in &mut self.tyres {
            let _ = tyre.prepare(world, ground);
        }
        self.gauge.add(start);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        if let Some(p) = &mut self.power {
            p.after(world);
        }
        let start = Instant::now();
        for tyre in &mut self.tyres {
            tyre.finish(world);
            out.extend(tyre.commits(world, ground));
        }
        self.gauge.add(start);
        let reading = self.reading(world);
        self.gauge.set(reading);
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn describe(&self) -> String {
        format!("{:?} at {:.1} m", self.phase, self.s)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self, saved(self.power.as_ref())?), "a pickup")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let gauge = Arc::clone(&self.gauge);
        let (kept, power): (Self, Option<Vec<u8>>) = part::read(bytes, "a pickup")?;
        *self = Self { gauge, power: loaded(self.power.take(), power)?, ..kept };
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.s);
        h.f64(self.time);
        h.u64(self.phase.code());
    }

    /// The flash goes over the steel body and jumps from one wheel's rim through its tyre to the ground, and leaves the tyre
    /// holed. A tyre until then at its placard pressure for good has its own air from here on.
    fn struck(&mut self, _charge: Coulombs, pick: u64) -> bool {
        let count = u64::try_from(self.tyres.len()).unwrap_or(1).max(1);
        let Some(tyre) = usize::try_from(pick % count).ok().and_then(|n| self.tyres.get_mut(n)) else { return false };
        let Some(size) = size() else { return false };
        let tyre = tyre.tyre_mut();
        if tyre.life().is_none() {
            tyre.live(Life::new(&size, size.placard, Kelvin::STANDARD_AMBIENT));
        }
        tyre.life_mut().map(|life| life.puncture(ARC_HOLE)).is_some()
    }

    fn place(&self, world: &World) -> Option<(Meters, Meters)> {
        world.pose(self.body).map(|p| (Meters::new(p.position.x), Meters::new(p.position.z)))
    }
}
