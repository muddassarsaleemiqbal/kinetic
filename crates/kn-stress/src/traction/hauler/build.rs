//! The hauler's bodies, joints and tyres, and its work as a machine on a terrain site.

use kn_couple_traction::GroundTyre;
use kn_math::{DQuat, DVec3};
use kn_net::fluid::DIESEL;
use kn_physics::{
    BodyId, Compliance, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, Notes, Pose, RowSide,
    World,
};
use kn_storage::tank::{Shape as TankShape, TankSpec};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{GRAVITY, World as Ground};
use kn_tyre::size::{Designation, Generated};
use kn_units::{Kelvin, Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Radians};

use super::air::Air;
use super::bed::{Bed, EMPTY, HOISTS};
use super::drive::Halt;
use super::plant::{Panel, Plant};
use crate::Hasher;
use crate::save::part;
use crate::scenes::machine::Act;
use crate::terrain::mud::Lane;
use crate::terrain::{Halved, Machine, halved};
use crate::traction::bench::haul::Parts;
use crate::traction::crawler::{body_moving, box_inertia};

/// The parts' masses, kg, and sizes, m: an empty 21.5 t hauler of the 25 t class with 22 t in its bed. Its front frame,
/// its rear frame with its body and load, the steering joint's yoke, each bogie beam, and each wheel (tyre, rim and
/// hub reduction).
const FRONT: (f64, DVec3) = (9_500.0, DVec3::new(3.4, 1.5, 2.4));
const REAR: (f64, DVec3) = (6_000.0 + LOAD, DVec3::new(5.6, 1.5, 2.6));
pub(crate) const LOAD: f64 = 22_000.0;
/// The whole machine's rear frame, whose body tips on it ([`super::bed`]), and where that frame's middle is.
const CHASSIS: (f64, DVec3) = (REAR.0 - LOAD - EMPTY - HOISTS, DVec3::new(5.0, 0.4, 0.9));
const CHASSIS_AT: DVec3 = DVec3::new(-2.7, 0.45, 0.0);
const YOKE: (f64, DVec3) = (300.0, DVec3::new(0.4, 0.8, 0.8));
const BEAM: (f64, DVec3) = (350.0, DVec3::new(1.9, 0.3, 0.2));
pub(super) const WHEEL: f64 = 750.0;
const ARM: (f64, DVec3) = (200.0, DVec3::new(ARM_LENGTH, 0.2, 0.2));
/// The front axle's suspension: each wheel at the end of a leading arm, 1 m from its pivot, on a strut of 1.6 Hz at two
/// fifths of critical damping (Gillespie, *Fundamentals of Vehicle Dynamics*, 1992, ch. 5, has road vehicles at 1 to 1.5
/// Hz and 0.2 to 0.4; a hauler rides stiffer). On its tyres alone the front axle hopped clear of a quarry's floor.
const ARM_LENGTH: f64 = 1.0;
const RIDE: f64 = 1.6;
const DAMPING: f64 = 0.4;
/// The whole machine's mass, kg.
pub(super) const MASS: f64 = FRONT.0 + REAR.0 + YOKE.0 + 2.0 * BEAM.0 + 2.0 * ARM.0 + 6.0 * WHEEL;
/// Where, laden and at rest, the front axle stands ahead of the steering joint, and the bogie's middle behind it, m; the bogie's axles either
/// side of its middle; the wheels' centres either side of the machine's middle line.
pub(super) const AHEAD: f64 = 1.3;
pub(super) const BEHIND: f64 = 3.7;
const SPREAD: f64 = 0.84;
const TRACK: f64 = 1.13;
/// The frames' centres along the machine from the joint, and over the wheels' centres, m.
const FRONT_AT: DVec3 = DVec3::new(1.6, 0.9, 0.0);
const REAR_AT: DVec3 = DVec3::new(-3.3, 1.1, 0.0);
const JOINT_AT: DVec3 = DVec3::new(0.0, 0.6, 0.0);
/// The tyre, a hauler's on the 25 t class.
const SIZE: &str = "23.5R25 **";
/// Its fuel tank on its front frame's side, m, and the fuel in it, L.
const TANK: (TankSpec, f64) = (
    TankSpec {
        shape: TankShape::Box,
        size: DVec3::new(1.4, 0.6, 0.6),
        density: DIESEL.density.value(),
        baffles: 1,
        walls: 0,
        pickup: DVec3::new(0.05, -0.27, 0.0),
    },
    260.0,
);
/// What its body holds heaped, m³: its 14 m³ struck and a fifth on them.
const HEAPED: f64 = 17.0;
/// The fold at the steering joint's stops, rad: 45°.
pub(super) const FOLD: f64 = core::f64::consts::FRAC_PI_4;

/// What each front wheel bears at rest, kg, behind it a `rear` whose mass stands so far along: the parts' moments about the bogie over the
/// axles' distance.
fn corner(rear: (f64, f64)) -> f64 {
    let about = |(mass, _): (f64, DVec3), x: f64| mass * (x + BEHIND);
    let sprung = about(FRONT, FRONT_AT.x) + rear.0 * (rear.1 + BEHIND) + about(YOKE, JOINT_AT.x);
    let axle = 2.0 * WHEEL * (AHEAD + BEHIND) + 2.0 * about(ARM, AHEAD - 0.5 * ARM_LENGTH);
    0.5 * (sprung + axle) / (AHEAD + BEHIND)
}

/// A front arm's spring at its pivot, and the angle it hangs under where it stands laden with a `rear` as [`corner`]'s, rad.
fn strut(rear: (f64, f64)) -> (Compliance, f64) {
    let sprung = corner(rear) - WHEEL - 0.5 * ARM.0;
    let k = sprung * (core::f64::consts::TAU * RIDE) * (core::f64::consts::TAU * RIDE);
    let c = 2.0 * DAMPING * libm::sqrt(k * sprung);
    let l2 = ARM_LENGTH * ARM_LENGTH;
    let compliance = Compliance {
        angular_stiffness: NewtonMetersPerRadian::new(k * l2),
        angular_damping: NewtonMeterSecondsPerRadian::new(c * l2),
        ..Compliance::default()
    };
    (compliance, sprung * GRAVITY / (k * ARM_LENGTH))
}

/// A wheel: its body, its hub, and its tyre's free radius.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Wheel {
    pub(super) body: BodyId,
    pub(super) hub: JointId,
    pub(super) radius: f64,
}

/// An articulated hauler.
#[derive(serde::Serialize, serde::Deserialize)]
pub(crate) struct Hauler {
    pub(super) lane: Lane,
    pub(super) front: BodyId,
    pub(super) rear: BodyId,
    /// The fold's hinge and the cylinders' row on it.
    pub(super) fold: (JointId, ExternalRowId),
    /// Front left, front right, then the bogies': left front and rear, right front and rear.
    pub(super) wheels: Vec<Wheel>,
    pub(super) tyres: Vec<GroundTyre>,
    /// The cranes that hold it by its front frame and by its bed while it is let down, each with its share of the weight, N.
    pub(super) cranes: [(BodyId, ExternalRowId, f64); 2],
    /// How far round its lane its front axle should be, m, and the time since it set off, s.
    pub(super) s: f64,
    pub(super) time: f64,
    /// What its driver's foot asks of the engine beside the miss in its speed, N at the wheels.
    pub(super) throttle: f64,
    /// Where on its lane it stops next to be loaded, if it does, m, and what its driver is doing about it.
    pub(super) stop: Option<f64>,
    pub(super) halt: Halt,
    /// Its brakes' air; its state is saved apart.
    #[serde(skip)]
    pub(super) air: Option<Air>,
    /// Its machinery, where it is a whole machine and no force at its wheels; saved apart.
    #[serde(skip)]
    pub(super) plant: Option<Box<Plant>>,
    /// The joint's yoke.
    yoke: BodyId,
    /// Its body with its load, where it tips.
    pub(super) bed: Option<Bed>,
}

/// The parts being joined.
struct Build<'a> {
    world: &'a mut World,
    /// The machine's frame: the steering joint's foot at the wheels' centres' height.
    pose: Pose,
    id: u32,
    /// Its speed as it is let down, m/s.
    speed: f64,
}

impl Build<'_> {
    /// A box part at `at` in the machine's frame, rolling along with it.
    fn part(&mut self, (mass, size): (f64, DVec3), at: DVec3) -> Option<BodyId> {
        let pose = Pose::new(self.pose.transform_point(at), self.pose.rotation);
        let along = self.pose.rotation * DVec3::X * self.speed;
        body_moving(self.world, (mass, size), box_inertia(mass, size), pose, self.id, (along, DVec3::ZERO))
    }

    /// A hinge at `at` in the machine's frame about its `axis`, between parts centred at `a` and `b`.
    fn hinge(&mut self, a: (BodyId, DVec3), b: (BodyId, DVec3), at: DVec3, axis: DVec3) -> Option<JointId> {
        let stop = (axis == DVec3::Y).then_some([Radians::new(-FOLD), Radians::new(FOLD)]);
        let desc = JointDesc::new(JointKind::Hinge { limits: stop }, at - a.1, at - b.1, axis);
        self.world.add_joint(a.0, b.0, &desc).ok()
    }

    /// A hinge at `at` about the machine's `z` on `spring`, between parts centred at `a` and `b`.
    fn sprung(&mut self, a: (BodyId, DVec3), b: (BodyId, DVec3), at: DVec3, spring: Compliance) -> Option<JointId> {
        let desc = JointDesc::new(JointKind::Hinge { limits: None }, at - a.1, at - b.1, DVec3::Z);
        self.world.add_joint(a.0, b.0, &desc.with_compliance(spring)).ok()
    }

    /// A wheel at `at` on part `on`, turning at the machine's speed, and its tyre, numbered `n`.
    fn wheel(&mut self, on: (BodyId, DVec3), at: DVec3, tyre: &Generated, n: u32) -> Option<(Wheel, GroundTyre)> {
        let r = tyre.free.value();
        // Its mass at 0.7 of its radius.
        let spin = WHEEL * (0.7 * r) * (0.7 * r);
        let size = DVec3::new(2.0 * r, 2.0 * r, tyre.width.value());
        let pose = Pose::new(self.pose.transform_point(at), self.pose.rotation);
        let turning = (self.pose.rotation * DVec3::X * self.speed, self.pose.rotation * DVec3::Z * (-self.speed / r));
        let body = body_moving(self.world, (WHEEL, size), [0.6 * spin, 0.6 * spin, spin], pose, self.id, turning)?;
        let hub = self.hinge(on, (body, at), at, DVec3::Z)?;
        let tyre = GroundTyre::new(self.world, (body, hub, self.id * 100 + n), DVec3::Z, *tyre, tyre.placard).ok()?;
        Some((Wheel { body, hub, radius: r }, tyre))
    }

    /// The crane's row that lifts `body`, holding nothing yet.
    fn crane(&mut self, body: BodyId) -> Option<ExternalRowId> {
        let point = self.world.pose(body)?.position;
        let lift = [RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO }];
        self.world.add_external_row(&lift, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()
    }
}

impl Hauler {
    /// The hauler numbered `id`, its front axle `s` metres round `lane`, rolling at `speed` on its tyres' free radius
    /// over level ground at height zero. `None` where a part of it cannot be built.
    pub(crate) fn new(world: &mut World, id: u32, road: (Lane, f64), speed: f64) -> Option<Self> {
        Self::built(world, id, road, speed, None).map(|(it, _)| it)
    }

    /// The same as a whole machine ([`Plant`]): its engine, its steering rams, discs in oil at `warm`, a retarder, and a body that holds `soil`
    /// and tips; rolling at `speed`.
    pub(crate) fn whole(
        world: &mut World,
        id: u32,
        road: (Lane, f64),
        speed: f64,
        (soil, warm): (Ledger, Kelvin),
    ) -> Option<Self> {
        let (mut it, rams) = Self::built(world, id, road, speed, Some(soil))?;
        let made = Plant::new(world, (id, [it.front, it.yoke]), (&it.wheels, &rams), (TANK, warm, speed))?;
        (it.plant, it.air) = (Some(Box::new(made)), None);
        // Its fold is its rams' now.
        let _ = world.remove_external_row(it.fold.1);
        Some(it)
    }

    /// Its bodies, joints and tyres, with a body that tips and holds `soil` where that is given.
    fn built(
        world: &mut World,
        id: u32,
        (lane, s): (Lane, f64),
        speed: f64,
        soil: Option<Ledger>,
    ) -> Option<(Self, Vec<Act>)> {
        let tyre = Generated::from(&Designation::parse(SIZE)?, None)?;
        let (x, z, heading, _) = lane.at(s);
        let rotation = DQuat::from_rotation_y(heading);
        let foot = DVec3::new(x, tyre.free.value(), z) - rotation * DVec3::X * AHEAD;
        let mut b = Build { world, pose: Pose::new(foot, rotation), id, speed };
        let front = (b.part(FRONT, FRONT_AT)?, FRONT_AT);
        let yoke = (b.part(YOKE, JOINT_AT)?, JOINT_AT);
        let (part, at) = if soil.is_some() { (CHASSIS, CHASSIS_AT) } else { (REAR, REAR_AT) };
        let rear = (b.part(part, at)?, at);
        let (bed, rams) = match soil {
            Some(soil) => Bed::new(b.world, id, (rear.0, b.pose, speed), soil).map(|(bed, rams)| (Some(bed), rams))?,
            None => (None, Vec::new()),
        };
        // Its rams lie along the frame.
        let behind = bed.as_ref().map_or((REAR.0, REAR_AT.x), |bed| {
            let mass = part.0 + HOISTS + bed.mass();
            (mass, ((part.0 + HOISTS) * at.x + bed.mass() * Bed::along()) / mass)
        });
        let fold = b.hinge(front, yoke, JOINT_AT, DVec3::Y)?;
        b.hinge(yoke, rear, JOINT_AT, DVec3::X)?;
        let (mut wheels, mut tyres) = (Vec::new(), Vec::new());
        let mut add = |(w, t): (Wheel, GroundTyre)| {
            wheels.push(w);
            tyres.push(t);
        };
        let (spring, droop) = strut(behind);
        for (n, side) in [(1, -TRACK), (2, TRACK)] {
            // The arm hangs down from its pivot, its wheel ahead of it.
            let (sin, cos) = (libm::sin(droop), libm::cos(droop));
            let at = DVec3::new(AHEAD, 0.0, side);
            let pivot = at - DVec3::new(ARM_LENGTH * cos, -ARM_LENGTH * sin, side * 0.3);
            let arm = (b.part(ARM, 0.5 * (at + pivot))?, 0.5 * (at + pivot));
            b.sprung(front, arm, pivot, spring)?;
            add(b.wheel(arm, at, &tyre, n)?);
        }
        for (n, side) in [(3, -TRACK), (5, TRACK)] {
            let at = DVec3::new(-BEHIND, 0.35, side * 0.55);
            let beam = (b.part(BEAM, at)?, at);
            b.hinge(rear, beam, at, DVec3::Z)?;
            for (k, along) in [(0, SPREAD), (1, -SPREAD)] {
                add(b.wheel(beam, DVec3::new(along - BEHIND, 0.0, side), &tyre, n + k)?);
            }
        }
        // The front frame's crane bears it, its wheels and what of the joint's yoke is its own; the rear's the rest.
        let first = (FRONT.0 + 2.0 * (WHEEL + ARM.0) + YOKE.0) * GRAVITY;
        let held = bed.as_ref().map_or(rear.0, |bed| bed.body);
        let rest = (behind.0 + 2.0 * BEAM.0 + 4.0 * WHEEL) * GRAVITY;
        let cranes = [(front.0, b.crane(front.0)?, first), (held, b.crane(held)?, rest)];
        let turn = [RowSide::Joint { joint: fold, j: DVec3::X }];
        let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let row = world.add_external_row(&turn, held).ok()?;
        let it = Self {
            lane,
            front: front.0,
            rear: rear.0,
            fold: (fold, row),
            wheels,
            tyres,
            cranes,
            s,
            time: 0.0,
            throttle: 0.0,
            stop: None,
            halt: Halt::Rolling,
            air: Some(Air::new()?),
            plant: None,
            yoke: yoke.0,
            bed,
        };
        Some((it, rams))
    }

    /// Its machinery, where it has any.
    pub(crate) fn plant(&mut self) -> Option<&mut Plant> {
        self.plant.as_deref_mut()
    }

    /// The same hauler, stopping `place` metres round its lane every time it comes there.
    pub(crate) fn stopping_at(mut self, place: f64) -> Self {
        self.stop = Some(self.s + (place - self.s).rem_euclid(self.lane.length()));
        self
    }

    /// Its machinery, to read.
    pub(crate) fn machinery(&self) -> Option<&Plant> {
        self.plant.as_deref()
    }

    /// What its panel shows, where it has machinery.
    pub(crate) fn panel(&self, world: &World) -> Option<Panel> {
        self.plant.as_ref().map(|p| p.read(world, self.bed.as_ref()))
    }

    /// Its bodies, for a drawing, where it is whole.
    pub(crate) fn parts(&self, world: &World) -> Option<Parts> {
        let plant = self.plant.as_ref()?;
        let mut links: Vec<BodyId> = Vec::new();
        for hub in self.wheels.iter().filter_map(|w| Some(world.joint_bodies(w.hub)?.0)) {
            if !links.contains(&hub) {
                links.push(hub);
            }
        }
        Some(Parts {
            front: self.front,
            rear: self.rear,
            yoke: self.yoke,
            helm: plant.wheel,
            bed: self.bed.as_ref().map(Bed::tray),
            links,
            wheels: self.wheels.iter().map(|w| w.body).collect(),
            shafts: plant.shafts(world),
        })
    }

    /// How far ahead of the steering joint its front axle stands, m.
    pub(crate) const fn axle() -> f64 {
        AHEAD
    }

    /// Its front frame.
    pub(crate) const fn front(&self) -> BodyId {
        self.front
    }

    /// Its fold now, rad, positive turning left.
    pub(crate) fn fold(&self, world: &World) -> f64 {
        match world.joint_motion(self.fold.0) {
            // The rear turns against the front the other way.
            Some(JointMotion::Turning { angle, .. }) => -angle.value(),
            _ => 0.0,
        }
    }

    /// Each wheel's load, N, as [`Hauler::wheels`] has them.
    #[cfg(test)]
    pub(super) fn loads(&self) -> Vec<f64> {
        self.tyres.iter().map(|t| t.tyre().load().value()).collect()
    }
}

impl Halved for Hauler {
    fn begin(&mut self, world: &mut World) {
        let _ = self.drive(world);
        if let Some(bed) = &mut self.bed {
            let _ = bed.load.prepare(world);
        }
    }

    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        GroundTyre::all_noted(&mut self.tyres, world, ground)
    }

    fn set(&mut self, world: &mut World, ground: &Ground) {
        for tyre in &mut self.tyres {
            let _ = tyre.prepare_left(world, ground);
        }
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        GroundTyre::all_after(&mut self.tyres, world, ground)
    }

    fn rest(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        if let Some(bed) = &mut self.bed {
            out.extend(bed.load.commits(world));
            // What a loader lets go of over it falls into it.
            out.extend(bed.load.catch(world, ground, HEAPED));
        }
        if let Some(plant) = &mut self.plant {
            let h = world.settings().step.value();
            plant.after(world, &self.tyres, h);
            if let Some(bed) = &mut self.bed {
                bed.weigh(world, plant.hoists(), h);
            }
        }
    }
}

impl Machine for Hauler {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        halved::commits(self, world, ground, out);
    }

    fn fill(&mut self, world: &mut World, _: u32, soil: &mut Ledger) -> bool {
        self.bed.as_mut().is_some_and(|bed| bed.load.fill(world, soil))
    }

    fn carried(&self) -> Ledger {
        self.bed.as_ref().map_or_else(Ledger::default, |bed| *bed.load.soil())
    }

    fn show(&self, _: &World, _: &mut crate::seen::Moving) {}

    fn describe(&self) -> String {
        format!("hauler {:.1} m round its road", self.s)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        let air = self.air.as_ref().map(Air::save).transpose()?;
        let plant = self.plant.as_ref().map(|p| p.save()).transpose()?;
        part::write(&(self, air, plant), "a hauler")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (hauler, kept, works): (Self, Option<Vec<u8>>, Option<Vec<u8>>) = part::read(bytes, "a hauler")?;
        let mut air = self.air.take();
        if let Some((air, kept)) = air.as_mut().zip(kept) {
            air.load(&kept)?;
        }
        let mut plant = self.plant.take();
        if let Some((plant, works)) = plant.as_mut().zip(works) {
            plant.load(&works)?;
        }
        *self = Self { air, plant, ..hauler };
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.s);
        h.f64(self.time);
        h.f64(self.throttle);
        for bar in self.air.iter().flat_map(Air::tanks) {
            h.f64(bar);
        }
    }

    fn place(&self, world: &World) -> Option<(Meters, Meters)> {
        world.pose(self.front).map(|p| (Meters::new(p.position.x), Meters::new(p.position.z)))
    }
}
