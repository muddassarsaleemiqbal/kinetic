//! One 4×4 of AW4 (`air-water.md` §5.1): a chassis box on four sprung wheels ([`super::wheel`]) with all four
//! driven, its skin cut into 64 panels in the wind with their occlusion (`kn_couple_air_water::AeroBody`), its sealed
//! underbody a shell in the water that lifts it as it wades (`HullBody`), the water's drag on what is under, an engine
//! whose flywheel turns on a hinge in the chassis breathing through a stock intake or a snorkel (`EngineIntake`, which
//! locks the crank once a cylinder draws more water than its clearance), and its cooling loop ([`super::cooling`]).
//!
//! The truck is generic, not a built machine (R1): a 2.6 t light truck's size and mass, its engine's 120 kW and its
//! cylinders those of `kn-couple-air-water`'s hydrolock case. A simple driver holds 12 m/s and its lane.

use kn_aero_surface::{Panel, Shape as AeroShape};
use kn_couple_air_water::{AeroBody, EngineIntake, HullBody, Medium, Swell};
use kn_flood::hydrolock::buckling;
use kn_flood::{Cylinder, Intake};
use kn_hydro::HydroMesh;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{
    AddedInertia, BodyDesc, BodyId, Burden, Drive, JointId, JointMotion, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared,
    MetersToFourth, NewtonMeterSecondsPerRadian, NewtonMeters, PascalSeconds, Pascals,
};

use super::cooling::{Cooling, Wet};
use super::heli::hinge;
use super::wheel::{Strut, Wheel};
use crate::seen::Roll;

/// The chassis's box (length x, height y, width z), m, and the truck's mass, kg.
const CHASSIS: (DVec3, f64) = (DVec3::new(5.2, 1.3, 1.9), 2_600.0);
/// The chassis's centre above the ground at rest, m.
pub const RIDE: f64 = 1.15;
/// The springs' mounts, chassis axes: ahead, height and to starboard; the front pair steers.
const MOUNTS: [(f64, f64); 4] = [(1.6, 0.85), (1.6, -0.85), (-1.6, 0.85), (-1.6, -0.85)];
/// The mounts' height in the chassis, m.
const MOUNT_HEIGHT: f64 = -0.45;
/// The sealed underbody that floats, chassis axes (its corners), m: 1.58 m³, 61 % of the truck's weight when under.
const SEALED: (DVec3, DVec3) = (DVec3::new(-1.8, -0.65, -0.55), DVec3::new(1.8, -0.25, 0.55));
/// The intake's mouth, chassis axes: behind the grille 0.7 m off the ground, or a snorkel's at the roof.
const MOUTH: (DVec3, DVec3) = (DVec3::new(2.2, -0.45, 0.6), DVec3::new(1.2, 1.0, 0.85));
/// The flywheel's place in the chassis, its mass, kg, and polar moment, kg·m².
const FLYWHEEL: (DVec3, f64, f64) = (DVec3::new(1.8, -0.2, 0.0), 15.0, 0.3);
/// The fan's lowest point, chassis axes: 0.6 m off the ground behind the core.
const FAN: DVec3 = DVec3::new(2.2, -0.55, 0.0);
/// The governor: the crank's speed, rad/s (2,100 rpm), N·m per rad/s of droop, and the most torque, N·m.
const GOVERNOR: (f64, f64, f64) = (220.0, 4.0, 350.0);
/// The engine's power at the wheels, W.
const POWER: f64 = 120_000.0;
/// The speed the driver holds on the road and through water deeper than [`DEEP`], m/s.
pub const CRUISE: (f64, f64) = (12.0, 2.5);
/// The depth the driver slows for, m, and how far ahead the driver looks for it, m.
const DEEP: (f64, f64) = (0.3, 25.0);
/// The drag coefficient of its wheels and axles in the water (Hoerner, *Fluid-Dynamic Drag*, 1965, ch. 3: a bluff body).
const WADING_DRAG: f64 = 1.0;
/// Fresh water, kg/m³, and gravity, m/s².
const WATER: (f64, f64) = (1_000.0, 9.806_65);
/// The manifold's vacuum at part throttle, Pa.
const VACUUM: f64 = 20_000.0;
/// The road's peak friction, dry and wet.
const GRIP: [f64; 2] = [0.9, 0.5];

/// What the truck finds under it at a point, world axes: dry where the water's surface is not above the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Underfoot {
    /// The water's surface height, m.
    pub level: f64,
    /// Its flow, m/s.
    pub flow: DVec3,
    /// The ground's height, m.
    pub bed: f64,
    /// The ground's upward unit normal.
    pub normal: DVec3,
    /// Its peak friction where it is no road, wet or dry: ice's.
    pub grip: Option<f64>,
}

impl Underfoot {
    /// Dry level ground at height 0.
    pub const ROAD: Self = Self { level: -1.0, flow: DVec3::ZERO, bed: 0.0, normal: DVec3::Y, grip: None };

    /// The water's depth, m, none on dry ground.
    #[must_use]
    pub fn depth(&self) -> f64 {
        det::max(self.level - self.bed, 0.0)
    }
}

/// The ground and its water by place.
pub type Course<'a> = &'a dyn Fn(DVec3) -> Underfoot;

/// A truck.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Truck {
    /// Its chassis's body.
    pub chassis: BodyId,
    crank: JointId,
    aero: AeroBody,
    hull: HullBody,
    intake: EngineIntake,
    wheels: [Wheel; 4],
    /// Its cooling loop.
    pub cooling: Cooling,
    /// Whether it breathes through a snorkel.
    pub snorkel: bool,
    lane: f64,
    drive: f64,
    /// The speed its driver holds on the road, m/s.
    pub cruise: f64,
    /// Where each wheel stands on the ground and what it bears there, N, at the last step.
    pub stands: [(DVec3, f64); 4],
}

/// A dynamic body of `shape` at `pose` with `(mass, moments)`, moving at `velocity` and turning at `spin`, in group
/// `group`.
fn dynamic(
    world: &mut World,
    (shape, pose): (Shape, Pose),
    (mass, moments): (f64, [f64; 3]),
    (velocity, spin): (DVec3, DVec3),
    group: u32,
) -> Option<BodyId> {
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose);
    desc.mass = Some(MassProperties {
        mass: Kilograms::new(mass),
        inertia: moments.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    });
    desc.velocity = velocity;
    desc.angular_velocity = spin;
    let id = world.add_body(&desc).ok()?;
    world.set_group(id, group);
    Some(id)
}

/// A box of `size` as panels, `counts` cells along x, y and z on each face: `[7, 2, 2]` gives 64.
pub(crate) fn skin(size: DVec3, counts: [u32; 3]) -> AeroShape {
    let h = size / 2.0;
    let [nx, ny, nz] = counts;
    let faces = [
        (DVec3::Z, DVec3::X * h.x, DVec3::Y * h.y, [nx, ny]),
        (-DVec3::Z, DVec3::X * h.x, DVec3::Y * h.y, [nx, ny]),
        (DVec3::X, DVec3::Z * h.z, DVec3::Y * h.y, [nz, ny]),
        (-DVec3::X, DVec3::Z * h.z, DVec3::Y * h.y, [nz, ny]),
        (DVec3::Y, DVec3::X * h.x, DVec3::Z * h.z, [nx, nz]),
        (-DVec3::Y, DVec3::X * h.x, DVec3::Z * h.z, [nx, nz]),
    ];
    let mut panels = Vec::new();
    for (normal, u, v, [nu, nv]) in faces {
        let face = normal * normal.abs().dot(h);
        let (du, dv) = (u / f64::from(nu), v / f64::from(nv));
        for j in 0..nv {
            for i in 0..nu {
                let (s, t) = (2.0 * f64::from(i) + 1.0 - f64::from(nu), 2.0 * f64::from(j) + 1.0 - f64::from(nv));
                let centroid = face + du * s + dv * t;
                panels.push(Panel { centroid, normal, half: [du, dv], edge: Meters::new(0.15), porosity: 0.0 });
            }
        }
    }
    AeroShape { panels, ..AeroShape::default() }
}

/// The hydrolock case's cylinder: 80 mm bore and stroke, a 140 mm rod, 10:1; and its rod's Euler load.
fn cylinder() -> (Cylinder, kn_units::Newtons) {
    let c = Cylinder { bore: Meters::new(0.08), stroke: Meters::new(0.08), rod: Meters::new(0.14), compression: 10.0 };
    let second = MetersToFourth::new(0.015 * 0.008_f64.powi(3) / 12.0);
    (c, buckling(Pascals::new(2.1e11), second, Meters::new(0.14)))
}

impl Truck {
    /// A truck at `at` on the ground heading along x at `speed`, holding the lane at `z = at.z`, in group `group`.
    #[must_use]
    pub fn add(world: &mut World, at: DVec3, speed: f64, snorkel: bool, group: u32) -> Option<Self> {
        let (size, mass) = CHASSIS;
        let i = |a: f64, b: f64| mass * (a * a + b * b) / 12.0;
        let moments = [i(size.y, size.z), i(size.x, size.z), i(size.x, size.y)];
        let centre = DVec3::new(at.x, RIDE, at.z);
        let motion = (DVec3::X * speed, DVec3::ZERO);
        let chassis = dynamic(world, (Shape::cuboid(size), Pose::at(centre)), (mass, moments), motion, group)?;
        let (place, fly_mass, polar) = FLYWHEEL;
        let shape = Shape::Cylinder { half_length: Meters::new(0.03), radius: Meters::new(0.2) };
        let pose = Pose::new(centre + place, DQuat::IDENTITY);
        let spin = DVec3::X * GOVERNOR.0;
        let fly =
            dynamic(world, (shape, pose), (fly_mass, [polar, polar / 2.0, polar / 2.0]), (motion.0, spin), group)?;
        let crank = hinge(world, (chassis, fly), centre + place, DVec3::X)?;
        let (cyl, rod) = cylinder();
        let mouth = Intake::round(if snorkel { MOUTH.1 } else { MOUTH.0 }, Meters::new(0.07));
        let intake = EngineIntake::new((chassis, crank), mouth, CubicMeters::new(0.002), (cyl, 4), rod);
        let shell = HydroMesh::block(SEALED.0, SEALED.1);
        let floating = shell.volume();
        let hull = HullBody::new(chassis, shell, AddedInertia::NONE, floating).dragged(PascalSeconds::new(1.0e-3));
        let mut aero = AeroBody::new(chassis, skin(size, [7, 2, 2]), Vec::new());
        aero.over_road(DVec3::X, DVec3::Y);
        let wheels = MOUNTS.map(|(x, z)| Wheel::new(DVec3::new(x, MOUNT_HEIGHT, z), x > 0.0, Strut::TRUCK));
        let cooling = Cooling::new(360.0)?;
        Some(Self {
            chassis,
            crank,
            aero,
            hull,
            intake,
            wheels,
            cooling,
            snorkel,
            lane: at.z,
            drive: 0.0,
            cruise: CRUISE.0,
            stands: [(DVec3::ZERO, 0.0); 4],
        })
    }

    /// Whether its engine still turns: no cylinder has locked on water.
    #[must_use]
    pub fn running(&self) -> bool {
        self.intake.lock().is_none()
    }

    /// The water its locked cylinder drew, m³ (0 while it runs).
    #[must_use]
    pub fn drowned(&self) -> f64 {
        self.intake.lock().map_or(0.0, |l| l.water.value())
    }

    /// The share of its weight the water carried at the last step.
    #[must_use]
    pub fn floating(&self) -> f64 {
        self.hull.last().force.y / (CHASSIS.1 * WATER.1)
    }

    /// The air for the coming step: the wind on its panels in `medium` (its gust and shelter already in the wind) and
    /// the cooling loop stepped `dt` s, its fan in what water of `course` reaches it.
    pub fn air(&mut self, world: &mut impl Burden, medium: &Medium, course: Course<'_>, dt: f64) {
        let _ = self.aero.load(world, medium);
        let (Some(pose), Some((v, _))) = (world.pose(self.chassis), world.velocity(self.chassis)) else { return };
        let pulley = match world.joint_motion(self.crank) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        };
        let heat = 12_000.0 + 0.9 * det::max(self.drive * v.dot(pose.rotation * DVec3::X), 0.0);
        let air = pose.rotation.inverse() * (medium.wind - v);
        let foot = pose.position + pose.rotation * FAN;
        let there = course(foot);
        let wet = (there.depth() > 0.0 && there.level > foot.y).then(|| Wet {
            depth: there.level - foot.y,
            density: KilogramsPerCubicMeter::new(WATER.0),
            past: pose.rotation.inverse() * (there.flow - v),
        });
        let _ = self.cooling.step((air, medium.density), wet, pulley, heat, dt);
    }

    /// The water for the coming step: [`Truck::swim`] and [`Truck::breathe`].
    pub fn wade(&mut self, world: &mut World, course: Course<'_>) {
        self.breathe(world, course);
        self.swim(world, course);
    }

    /// What its intake draws in the coming step: water once its mouth is under, which stops the crank.
    pub fn breathe(&mut self, world: &mut World, course: Course<'_>) {
        let density = KilogramsPerCubicMeter::new(WATER.0);
        let _ = self.intake.sample(
            world,
            &|p| Meters::new(course(p).level),
            Pascals::new(VACUUM),
            (density, MetersPerSecondSquared::new(WATER.1)),
        );
    }

    /// The water on it for the coming step: the sealed underbody's lift and drag, and the drag on its wheels.
    pub fn swim(&mut self, world: &mut impl Burden, course: Course<'_>) {
        let density = KilogramsPerCubicMeter::new(WATER.0);
        let at = world.pose(self.chassis).map_or(DVec3::ZERO, |p| p.position);
        let swell = Swell { current: course(at).flow, ..Swell::CALM };
        let _ = self.hull.load_in(world, density, &|p| Meters::new(course(p).level), swell);
        let (Some(pose), Some((v, _))) = (world.pose(self.chassis), world.velocity(self.chassis)) else { return };
        let here = course(pose.position);
        let depth = here.depth();
        if depth <= 0.0 {
            return;
        }
        let relative = DVec3::new(here.flow.x - v.x, 0.0, here.flow.z - v.z);
        let speed = relative.length();
        if speed <= 0.0 {
            return;
        }
        // The wheels and axles to 0.5 m, half solid; the body over them is its hull's.
        let under = 0.5 * det::min(depth, 0.5);
        let along = pose.rotation.inverse() * relative / speed;
        let area = under * (along.x.abs() * CHASSIS.0.z + along.z.abs() * CHASSIS.0.x);
        let force = relative * (0.5 * WATER.0 * WADING_DRAG * area * speed);
        world.apply_force(
            self.chassis,
            force,
            DVec3::new(pose.position.x, here.bed + 0.5 * det::min(depth, 0.5), pose.position.z),
        );
    }

    /// Its wheels as they stand and turn.
    #[must_use]
    pub fn seen(&self, world: &World) -> Vec<Roll> {
        world.pose(self.chassis).map_or_else(Vec::new, |pose| self.wheels.iter().map(|w| w.seen(&pose)).collect())
    }

    /// The driver and the road for the coming step: the governor on the crank, the steering toward its lane, and
    /// each wheel's spring, tyre and drive on `course`'s ground, wet where water stands on it.
    pub fn drive(&mut self, world: &mut impl Burden, course: Course<'_>) {
        // The road or the water under its floor, for its air.
        self.aero.above(world.world(), |p| Some(Meters::new(det::max(course(p).level, course(p).bed))));
        let running = self.running();
        let torque = match world.joint_motion(self.crank) {
            Some(JointMotion::Turning { rate, .. }) if running => {
                det::clamp(GOVERNOR.1 * (GOVERNOR.0 - rate.value()), 0.0, GOVERNOR.2)
            }
            _ => 0.0,
        };
        let held = Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(0.0) };
        world.set_joint_drive(self.crank, held);
        let (Some(pose), Some((v, w))) = (world.pose(self.chassis), world.velocity(self.chassis)) else { return };
        let ahead = pose.rotation * DVec3::X;
        let speed = v.dot(ahead);
        let mass = CHASSIS.1;
        let deep = course(pose.position).depth() > DEEP.0 || course(pose.position + ahead * DEEP.1).depth() > DEEP.0;
        let cruise = if deep { det::min(CRUISE.1, self.cruise) } else { self.cruise };
        self.drive = if running {
            det::clamp(mass * 1.5 * (cruise - speed), -3.0 * mass, POWER / det::max(speed, 3.0))
        } else {
            0.0
        };
        let steer = det::clamp(0.02 * (pose.position.z - self.lane) + 1.0 * ahead.z + 0.05 * v.z, -0.4, 0.4);
        for (wheel, stands) in self.wheels.iter_mut().zip(&mut self.stands) {
            let at = pose.position + pose.rotation * wheel.mount;
            let under = course(at);
            let mu = under.grip.unwrap_or(if under.depth() > 0.0 { GRIP[1] } else { GRIP[0] });
            let load = wheel.press(
                world,
                (self.chassis, pose, (v, w)),
                (under.bed, under.normal),
                (steer, 0.25 * self.drive, mu),
            );
            *stands = (DVec3::new(at.x, under.bed, at.z), load);
        }
    }
}
