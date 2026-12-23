//! A stern drive (`docs/catalogue/marine.md`, `drive_leg`; `air-water-hydro.md` §5.1): the planing boat of [`super::runabout`] under its own
//! diesel, through a leg hung on its transom that swings up and down on a cylinder.
//!
//! Nothing sets the boat's trim. The screw pushes along the leg wherever the cylinder has it, a metre under the boat's weight: swung in, it
//! presses the bow down and the boat runs wet; out, it lifts the bow and the boat runs on less of its bottom, until it is lifted so far that it
//! will not lie still or the screw comes up to the surface and draws air. What it strikes lifts the leg against the cylinder's relief valve, stops
//! the screw on its rubber hub ([`kn_drivetrain::leg`]) and may take the skeg off. Its dogs go in quietly at an idle, and with a blow its hub gives at with the
//! engine racing.

use kn_couple_air_water::HullBody;
use kn_drivetrain::leg::{Dogs, Gear, Hub, Leg, Side, Turned};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_hydro::{BSeries, Immersion, Screw};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{
    CubicMeters, Joules, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    MetersPerSecondSquared, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, Newtons, Pascals,
    Radians, RadiansPerSecond, Seconds,
};

use super::boat::{GRAVITY, SEA};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use super::runabout::{HEIGHT, HULL, SIZE, afloat};
use super::seen::{Seen, screw};
use super::shell::vee;
use crate::machines::specs::four_five;

const RPM: f64 = core::f64::consts::PI / 30.0;
/// The leg's hinge on the transom, and its screw's and its skeg's foot, from the boat's centre of mass, m.
const HINGE: DVec3 = DVec3::new(-HULL.2 - 0.1, 0.1, 0.0);
const SCREW: DVec3 = DVec3::new(-HULL.2 - 0.5, -HEIGHT - 0.24, 0.0);
const FOOT: f64 = -HEIGHT - 0.55;
/// The leg: its box, m, and its mass, kg.
const LEG: (DVec3, f64) = (DVec3::new(0.34, 1.0, 0.1), 110.0);
/// How far it swings in and up, rad.
const SWINGS: [f64; 2] = [-1.0, 0.12];
/// Its trim cylinder at the hinge: stiffness, N·m/rad, damping, N·m·s/rad, the torque its relief valve lets go at, N·m, and how fast the pump
/// moves it, rad/s.
const CYLINDER: [f64; 4] = [3.0e5, 6.0e3, 3.5e3, 0.12];
/// The leg's drag area in the water a metre deep, m²/m, and its side's as a fin: the slope of its lift, /rad.
const DRAG: f64 = 0.012;
const FIN: f64 = 2.0;
/// Its screw, the engine's turns to one of the screw, the crank's inertia with what turns with it, and the screw's with its water, kg·m².
const BLADES: BSeries = BSeries { diameter: Meters::new(0.46), pitch_ratio: 1.3, area_ratio: 0.7, blades: 3 };
const RATIO: f64 = 1.35;
const TURNS: [f64; 2] = [1.6, 0.12];
/// The engine's speeds: idling, and flat out, rad/s.
const SPEEDS: [f64; 2] = [750.0 * RPM, 2_300.0 * RPM];
/// The force along the boat that takes a cast skeg off at its root, N: 160 MPa on 12 mm by 200 mm at 0.12 m.
const SKEG: f64 = 1.07e5;
/// What stops a screw against rock, N·m·s/rad.
const STOPS: f64 = 800.0;
/// The boulder: its radius and how far its top is under the water, m, and how far ahead it is put, m.
const BOULDER: [f64; 3] = [1.2, 0.5, 45.0];
/// The trims it runs at, rad out: tucked in, its best, and too far.
const TRIMS: [f64; 3] = [-0.1, 0.07, 0.24];

/// What it does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Does {
    /// Sets off with its leg tucked in.
    #[default]
    Tucked,
    /// Runs with it trimmed out.
    Trimmed,
    /// Has it out too far.
    Lifted,
    /// Meets a boulder, trimmed as it should be.
    Strikes,
    /// Is thrown into gear with the engine racing.
    Slams,
}

/// How it goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Driven {
    /// Its speed, m/s, and its bow's rise, rad.
    pub speed: f64,
    /// Its trim.
    pub trim: f64,
    /// How far out its leg is, rad.
    pub leg: f64,
    /// Its screw's thrust, N, and how much of it the water and the air leave it.
    pub thrust: f64,
    /// See `thrust`.
    pub kept: f64,
    /// Its engine's and its screw's speed, rad/s.
    pub turning: [f64; 2],
    /// How hard its rubber hub is twisted, N·m.
    pub torque: f64,
}

/// The bench.
pub struct SternDrive {
    scene: Scene,
    hull: Option<HullBody>,
    hung: Option<(BodyId, JointId)>,
    engine: Option<Engine>,
    /// Its leg's gears and hub.
    pub leg: Leg,
    /// What it does.
    pub does: Does,
    /// Whether its skeg is still on, and how often its screw has struck.
    pub skeg: bool,
    /// See `skeg`.
    pub struck: u32,
    blades: BSeries,
    boulder: Option<BodyId>,
    /// The crank's angle and speed, the screw's.
    theta: f64,
    omega: f64,
    screw: (f64, f64),
    /// Where the cylinder holds the leg, rad out, and how long it has done what it does, s.
    held: f64,
    since: f64,
    touching: bool,
    /// The force along it that it was struck with in the last step, N.
    blow: f64,
    driven: Option<Driven>,
}

impl Default for SternDrive {
    fn default() -> Self {
        Self::new()
    }
}

impl SternDrive {
    /// It at rest, its engine idling out of gear.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let shell = vee(SIZE, HULL.0, 16, DVec3::new(HULL.2, HEIGHT, 0.0));
        let rides = -kn_hydro::waterline(&shell, CubicMeters::new(HULL.1 / SEA)).value();
        let pose = Pose::at(DVec3::Y * rides);
        let hull = afloat(world, pose, 0.0);
        let hung = hull.as_ref().and_then(|h| hang(world, h.body, pose));
        let engine = four_five(Some(Governor::placed(SPEEDS[0], 0.05, TURNS[0], 600.0, 6.0)))
            .and_then(|spec| Engine::new(spec, 0.0, 101_325.0, 288.15, 363.15).ok());
        Self {
            scene,
            hull,
            hung,
            engine,
            leg: geared(),
            does: Does::Tucked,
            skeg: true,
            struck: 0,
            blades: BLADES,
            boulder: None,
            theta: 0.0,
            omega: SPEEDS[0],
            screw: (0.0, 0.0),
            held: TRIMS[0],
            since: 0.0,
            touching: false,
            blow: 0.0,
            driven: None,
        }
    }

    /// The bench's one act: the next thing it does; after the last, a new boat.
    pub fn act(&mut self) {
        self.does = match self.does {
            Does::Tucked => Does::Trimmed,
            Does::Trimmed => Does::Lifted,
            Does::Lifted => Does::Strikes,
            Does::Strikes => Does::Slams,
            Does::Slams => return *self = Self::new(),
        };
        self.since = 0.0;
        if self.does == Does::Strikes
            && let Some(at) = self.place()
        {
            let [radius, under, ahead] = BOULDER;
            let place = Pose::at(DVec3::new(at.x + ahead, -under - radius, at.z));
            let rock = BodyDesc::fixed(Shape::Sphere { radius: Meters::new(radius) }, Material::CONCRETE, place);
            self.boulder = self.scene.world_mut().add_body(&rock).ok();
        }
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = 1.0 / f64::from(STEPS);
        for _ in 0..PER_FRAME {
            self.load(dt);
            let _ = self.scene.step();
            self.since += dt;
            self.feel();
        }
    }

    /// What its driver asks for: the gear, the engine's speed, and how far out the leg goes.
    fn asked(&self) -> (Gear, f64, f64) {
        let [idle, full] = SPEEDS;
        match self.does {
            Does::Tucked if self.since < 1.0 => (Gear::Neutral, idle, TRIMS[0]),
            Does::Tucked if self.since < 3.0 => (Gear::Ahead, idle, TRIMS[0]),
            Does::Tucked => (Gear::Ahead, full, TRIMS[0]),
            Does::Trimmed | Does::Strikes => (Gear::Ahead, full, TRIMS[1]),
            Does::Lifted => (Gear::Ahead, full, TRIMS[2]),
            // Throttled back out of gear until it lies still, then revved, and thrown in.
            Does::Slams if self.since < 12.0 => (Gear::Neutral, idle, TRIMS[0]),
            Does::Slams if self.since < 14.0 => (Gear::Neutral, full, TRIMS[0]),
            Does::Slams => (Gear::Ahead, full, TRIMS[0]),
        }
    }

    /// The forces for the coming step.
    fn load(&mut self, dt: f64) {
        let (gear, speed, trim) = self.asked();
        self.held += det::clamp(trim - self.held, -CYLINDER[3] * dt, CYLINDER[3] * dt);
        if let Some(governor) = self.engine.as_mut().and_then(|e| e.governor.as_mut()) {
            governor.setpoint = speed;
        }
        let world = self.scene.world_mut();
        let Some(hull) = &mut self.hull else { return };
        let density = KilogramsPerCubicMeter::new(SEA);
        let _ = hull.load(world, density, &|_: DVec3| Meters::ZERO);
        let Some((body, hinge)) = self.hung else { return };
        let (Some(pose), Some((v, w)), Some(boat)) = (world.pose(body), world.velocity(body), world.pose(hull.body))
        else {
            return;
        };
        let out = swing(world, hinge, self.held);
        // Its helmsman holds it on its course by turning the leg.
        let bow = boat.rotation * DVec3::X;
        let turning = world.velocity(hull.body).map_or(0.0, |(_, w)| w.y);
        let steer = det::clamp(0.6 * turning - 1.5 * det::atan2(bow.z, bow.x), -0.4, 0.4);
        let turned = pose.rotation * DQuat::from_rotation_y(steer);
        let (ahead, side) = (turned * DVec3::X, turned * DVec3::Z);
        let at = pose.transform_point(SCREW - middle());
        let there = v + w.cross(at - pose.position);
        let (way, slip) = (there.dot(ahead), there.dot(side));
        let depth = -at.y;
        let immersion = (depth > 0.0).then_some(Immersion {
            depth: Meters::new(depth),
            atmosphere: Pascals::new(101_325.0),
            vapour: Pascals::new(1_705.0),
            gravity: MetersPerSecondSquared::new(GRAVITY),
        });
        let (turns, thrust, kept) = self.turn(way, immersion.as_ref(), gear, dt);
        let world = self.scene.world_mut();
        world.apply_force(body, ahead * thrust, at);
        // The leg's own drag, and its side as a fin.
        let wet = det::clamp(depth + 0.35, 0.0, 1.2);
        let push = 0.5 * SEA * wet;
        let fin = -push * LEG.0.x * FIN * way.abs() * slip;
        world.apply_force(body, ahead * (-push * DRAG * way * way.abs()) + side * fin, at);
        self.driven = Some(Driven {
            speed: v.x,
            trim: det::asin(det::clamp(bow.y, -1.0, 1.0)),
            leg: out,
            thrust,
            kept,
            turning: [self.omega, self.screw.1],
            torque: turns.torque.value(),
        });
    }

    /// Turns the engine, the leg and the screw for `dt` with water coming at `way` m/s; what the leg did, the thrust, N, and its share kept.
    fn turn(&mut self, way: f64, immersion: Option<&Immersion>, gear: Gear, dt: f64) -> (Turned, f64, f64) {
        let (density, blades) = (KilogramsPerCubicMeter::new(SEA), Screw::Open(self.blades));
        let water =
            |s: f64| immersion.map(|i| blades.loads(density, RadiansPerSecond::new(s), MetersPerSecond::new(way), i));
        let now = water(self.screw.1);
        let resists = |s: f64| water(s).map_or(0.0, |l| l.torque.value());
        let nudge = det::max(1e-3 * self.screw.1.abs(), 1e-2);
        let slope = det::max((resists(self.screw.1 + nudge) - resists(self.screw.1)) / nudge, 0.0);
        let stopped = if self.touching { STOPS } else { 0.0 };
        let given = self.engine.as_mut().map(|e| e.step(&Inputs::warm(self.theta, self.omega, dt, 0.0)));
        let (pull, soft) = given.map_or((0.0, 0.0), |o| (o.torque, o.damping));
        let side = |speed: f64, torque: f64, damping: f64, inertia: f64| Side {
            speed: RadiansPerSecond::new(speed),
            torque: NewtonMeters::new(torque),
            damping: NewtonMeterSecondsPerRadian::new(damping),
            inertia: KilogramMetersSquared::new(inertia),
        };
        // The engine's torque is what it gives at rest over the step's own change; the leg's sides take it at the speed they have.
        let square = RATIO * RATIO;
        let engine = side(self.omega / RATIO, (pull - soft * self.omega) * RATIO, soft * square, TURNS[0] * square);
        let spins = self.screw.1;
        let screw = side(spins, -resists(spins) - stopped * spins, slope + stopped, TURNS[1]);
        let out = self.leg.step(&engine, &screw, gear, Seconds::new(dt));
        self.omega = det::max(out.speeds[0].value() * RATIO, 0.0);
        self.theta += self.omega * dt;
        let turned = out.speeds[1].value();
        self.screw = ((self.screw.0 + turned * dt).rem_euclid(core::f64::consts::TAU), turned);
        (out, now.map_or(0.0, |l| l.thrust.value()), now.map_or(0.0, |l| l.kept))
    }

    /// What the leg struck in the last step.
    fn feel(&mut self) {
        let (Some((body, _)), Some(rock)) = (self.hung, self.boulder) else { return };
        let world = self.scene.world();
        let mut touches = Vec::new();
        world.touches(body, &mut touches);
        let hard: f64 = touches.iter().map(|t| t.force.x.abs()).sum();
        // One blow can fall across two steps.
        if hard + self.blow > SKEG {
            self.skeg = false;
        }
        self.blow = hard;
        // Its blades reach the rock where their disc does.
        let (Some(leg), Some(stone)) = (world.pose(body), world.pose(rock)) else { return };
        let hub = leg.transform_point(SCREW - middle());
        let near = (hub - stone.position).length() - BOULDER[0];
        let touching = near < 0.5 * BLADES.diameter.value();
        if touching && !self.touching {
            self.struck += 1;
            // Bent forward at their tips to a finer pitch.
            self.blades.pitch_ratio *= 0.92;
        }
        self.touching = touching;
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Where the boat is.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        Some(self.world().pose(self.hull.as_ref()?.body)?.position)
    }

    /// The boat's body, whose shell is drawn for it.
    #[must_use]
    pub fn boat(&self) -> Option<BodyId> {
        Some(self.hull.as_ref()?.body)
    }

    /// How it goes.
    #[must_use]
    pub const fn driven(&self) -> Option<Driven> {
        self.driven
    }

    /// The hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        let Some(hull) = &self.hull else { return Vec::new() };
        let Some(pose) = self.world().pose(hull.body) else { return Vec::new() };
        hull.shell.triangles().map(|t| t.map(|v| pose.transform_point(v))).collect()
    }

    /// Its screw, its skeg and its trim cylinder, to draw.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        let world = self.world();
        let (Some((body, _)), Some(boat)) = (self.hung, self.boat().and_then(|b| world.pose(b))) else { return out };
        let Some(leg) = world.pose(body) else { return out };
        let shaft = Pose::at(SCREW - middle());
        out.sweeps.push(screw(Screw::Open(self.blades), leg.compose(&shaft), self.screw.0, self.screw.1));
        // The gearcase the screw turns on.
        out.plates.push((DVec3::new(0.5, 0.13, 0.13), leg.compose(&Pose::at(shaft.position + DVec3::X * 0.3))));
        if self.skeg {
            let down = SCREW.y - 0.065 - FOOT;
            let at = DVec3::new(SCREW.x + 0.2, FOOT + 0.5 * down, 0.0) - middle();
            out.plates.push((DVec3::new(0.2, down, 0.012), leg.compose(&Pose::at(at))));
        }
        let ends =
            [boat.transform_point(DVec3::new(-HULL.2, -0.45, 0.0)), leg.transform_point(DVec3::new(0.0, 0.05, 0.0))];
        let way = ends[1] - ends[0];
        let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
        for side in [-0.09, 0.09] {
            let at = 0.5 * (ends[0] + ends[1]) + boat.rotation * (DVec3::Z * side);
            out.plates.push((DVec3::new(way.length(), 0.05, 0.05), Pose::new(at, turn)));
        }
        out
    }
}

/// The leg's middle on the boat, level, m.
fn middle() -> DVec3 {
    DVec3::new(SCREW.x + 0.1, HINGE.y + 0.05 - 0.5 * LEG.0.y, 0.0)
}

/// The leg on the boat `hull` at `pose`, on its hinge.
fn hang(world: &mut World, hull: BodyId, pose: Pose) -> Option<(BodyId, JointId)> {
    let (size, mass) = LEG;
    let shape = Shape::cuboid(size);
    let about = |a: f64, b: f64| mass * (a * a + b * b) / 12.0;
    let inertia = [about(size.y, size.z), about(size.x, size.z), about(size.x, size.y)];
    let desc =
        BodyDesc::dynamic(shape, Material::ALUMINIUM, pose.compose(&Pose::at(middle()))).with_mass(MassProperties {
            mass: Kilograms::new(mass),
            inertia: inertia.map(KilogramMetersSquared::new),
            volume: shape.volume(),
        });
    let body = world.add_body(&desc).ok()?;
    world.set_group(hull, 1);
    world.set_group(body, 1);
    let limits = Some(SWINGS.map(Radians::new));
    let desc = JointDesc::new(JointKind::Hinge { limits }, HINGE, HINGE - middle(), DVec3::Z);
    Some((body, world.add_joint(hull, body, &desc).ok()?))
}

/// Holds the leg `held` rad out with its cylinder for the coming step, giving at its relief valve; how far out it is.
fn swing(world: &mut World, hinge: JointId, held: f64) -> f64 {
    let Some(JointMotion::Turning { angle, rate }) = world.joint_motion(hinge) else { return 0.0 };
    let [stiff, damping, relief, _] = CYLINDER;
    let dt = world.settings().step.value();
    // Out is against the hinge's own way round.
    let spring = -stiff * (angle.value() + held);
    let soft = damping + dt * stiff;
    // Pressed out harder than the valve holds, it goes, on the oil it still has to throttle.
    let (torque, damping) =
        if spring - soft * rate.value() > relief { (relief, 0.02 * damping) } else { (spring, soft) };
    let drive = Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(damping) };
    world.set_joint_drive(hinge, drive);
    -angle.value()
}

/// The leg's dogs, hub and gears: a 130 kW leg's (estimates, like those of `kn_drivetrain::leg`'s own tests).
fn geared() -> Leg {
    let dogs = Dogs {
        count: 3,
        gap: Radians::new(0.6),
        size: [0.03, 0.012, 0.006].map(Meters::new),
        sleeve: (Kilograms::new(0.4), KilogramMetersSquared::new(4e-4)),
        pushed: [250.0, 60.0].map(Newtons::new),
        steel: [1.5e9, 6e9].map(Pascals::new),
        holds: [0.05, 0.1],
    };
    let hub = Hub {
        twist: (NewtonMetersPerRadian::new(8e3), NewtonMeterSecondsPerRadian::new(8.0)),
        holds: (NewtonMeters::new(1_800.0), 0.6),
        burns: Joules::new(4e4),
    };
    Leg::new(dogs, hub)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs it for `seconds`; how it went, frame by frame.
    fn runs(boat: &mut SternDrive, seconds: usize) -> Vec<Driven> {
        (0..60 * seconds)
            .map(|_| {
                boat.frame();
                boat.driven().unwrap()
            })
            .collect()
    }

    /// Savitsky's trim for the boat with its leg's push on it: `T sin δ` more weight, and its centre further aft by the push's moment about it.
    fn savitsky(at: &Driven) -> f64 {
        let weight = HULL.1 * GRAVITY + at.thrust * det::sin(at.leg - at.trim);
        let moment = at.thrust * (SCREW.x.abs() * det::sin(at.leg) + SCREW.y.abs() * det::cos(at.leg));
        let hull = kn_hydro::Planing { beam: Meters::new(SIZE.z), deadrise: Radians::new(HULL.0) };
        let mass = Kilograms::new(weight / GRAVITY);
        let centre = Meters::new(HULL.2 - moment / weight);
        let speed = MetersPerSecond::new(at.speed);
        kn_hydro::planing::equilibrium(&hull, mass, centre, speed, &super::super::boat::water()).unwrap().trim.value()
    }

    /// Tucked in it runs at 4.7° of trim at 12.5 m/s and with its leg 13° out at 5.1°, where Savitsky with the leg's push has 4.4° and 5.0°. Then
    /// it meets a boulder.
    #[test]
    fn its_leg_trims_it_kicks_up_and_slips() {
        let mut boat = SternDrive::new();
        let tucked = *runs(&mut boat, 26).last().unwrap();
        boat.act();
        let _ = runs(&mut boat, 1);
        boat.act();
        let lifted = *runs(&mut boat, 9).last().unwrap();
        println!("{tucked:?} {lifted:?} {} {}", savitsky(&tucked), savitsky(&lifted));
        let ([low, high], [by, far]) = ([tucked.trim, lifted.trim], [savitsky(&tucked), savitsky(&lifted)]);
        assert!((low / by - 1.0).abs() < 0.1 && (high / far - 1.0).abs() < 0.1);
        assert!(((high - low) / (far - by) - 1.0).abs() < 0.3);
        assert!(boat.leg.gear == Gear::Ahead && boat.leg.grip > 0.999);
        // The boulder: it swings up past half a radian, loses its skeg, and its screw stops on its hub; the gears are whole and it comes back
        // down to where the cylinder holds it.
        boat.act();
        let struck = runs(&mut boat, 9);
        let most = |f: fn(&Driven) -> f64| struck.iter().map(f).fold(0.0, f64::max);
        println!("{} {} {:?} {:?}", most(|d| d.leg), most(|d| d.torque), boat.leg, struck.last().unwrap());
        assert!(most(|d| d.leg) > 0.5 && !boat.skeg && (1..=2).contains(&boat.struck));
        assert!((0.4..0.9).contains(&boat.leg.grip) && most(|d| d.torque) <= 1_800.0);
        assert!((struck.last().unwrap().leg - TRIMS[1]).abs() < 0.03);
        // Thrown in from 2,300 rpm its dogs still take it, and its hub gives.
        boat.act();
        let grip = boat.leg.grip;
        let _ = runs(&mut boat, 15);
        println!("{:?}", boat.leg);
        assert!(boat.leg.gear == Gear::Ahead && boat.leg.grip < grip);
    }
}
