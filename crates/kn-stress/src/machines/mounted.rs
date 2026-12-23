//! Bench 1's second station (`machines.md` §6.2, "mount rocking"; `machines-engines.md` §3.4): MECH-05's diesel, built
//! with three, four or six cylinders, its block a body on four rubber mounts and its crank a hinge in it, held by a
//! dynamometer that stands on the floor. The block leans by the torque it gives the dynamometer, shudders on its mounts
//! as it is cranked and as it stops, and at speed passes the floor what its mounts let through of its shaking.
//!
//! Its mounts can have hardened with age and one of them torn ([`Mounts`]; `kn_wear::RubberMount`): the block then hangs on three and stands on the
//! fourth's snubber.
//!
//! Each step: the engine reads the crank's angle and speed in the block; its torque, with the starter's while that
//! turns it, drives the hinge, so the block takes the opposite; its pistons' unbalanced forces and couples push the
//! block ([`EngineBlock::shake`]); and the dynamometer's torque holds the crank from outside.

use core::f64::consts::{PI, TAU};

use kn_couple_machines::EngineBlock;
use kn_engine::engine::{Engine, EngineSpec, Inputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Mount, Mounting,
    Pose, Settings, Shape, World,
};
use kn_units::{
    CubicMeters, Kelvin, KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters,
    NewtonsPerMeter, Seconds,
};
use kn_wear::RubberMount;

use super::specs::four_five;

const DT: f64 = 1.0 / 240.0;
/// The governor's speeds at a shut and an open hand throttle, rpm.
pub const IDLE: f64 = 800.0;
/// The governed speed at full hand throttle, rpm.
pub const FAST: f64 = 2200.0;
/// A block's mass, kg a cylinder, its breadth and height and the length its ends add to the cylinders' spacing, m
/// (estimates of a 4.5 L diesel's 450 kg dressed and its size).
const BLOCK: (f64, [f64; 2], f64) = (112.0, [0.55, 0.75], 0.25);
/// Its centre of mass over its crank, and its mounts' height from the centre and half breadth, m.
const CRANK_BELOW: f64 = 0.15;
const MOUNTS: [f64; 2] = [-0.2, 0.28];
/// The mounts' loss factor, and the ratio of a rubber sandwich's stiffness across to along (Rivin 2003's range for
/// engine mounts is about 0.1 to 0.2 and a third to a half).
const LOSS: f64 = 0.15;
const SHEAR: f64 = 0.4;
/// Their snubbers: the travel, m, and how many times the mount's stiffness.
const SNUB: (f64, f64) = (8e-3, 20.0);
/// A mount's rubber, m³, and its thickness, m; how warm it stands in an engine's room, °C, and what a year works it, h (estimates).
const RUBBER: (f64, f64) = (1.5e-4, 0.04);
const ROOM: (f64, f64) = (70.0, 600.0);
/// The starter at the crank: its stall torque, N·m a cylinder, and its free speed, rad/s; it lets go at 400 rpm.
const STARTER: (f64, f64) = (180.0, 32.0);
const RELEASE: f64 = 400.0 * PI / 30.0;
/// The time the reading's means and greatest are taken over, s.
const WINDOW: f64 = 0.5;

/// Which engine stands on the mounts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Build {
    /// An inline four without balance shafts: it shakes up and down twice a turn.
    FourBare,
    /// The same with Lanchester's shafts.
    FourShafts,
    /// An inline three without a balance shaft: it nods and swings once a turn.
    Three,
    /// An inline six: balanced.
    Six,
}

impl Build {
    /// Every build, in the bench's order.
    pub const ALL: [Self; 4] = [Self::FourBare, Self::FourShafts, Self::Three, Self::Six];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::FourBare => "inline four, no balance shafts",
            Self::FourShafts => "inline four with balance shafts",
            Self::Three => "inline three, no balance shaft",
            Self::Six => "inline six",
        }
    }

    const fn cylinders(self) -> u32 {
        match self {
            Self::FourBare | Self::FourShafts => 4,
            Self::Three => 3,
            Self::Six => 6,
        }
    }

    /// The 4.5 L four's build with this one's cylinders, its air path and flywheel sized with them.
    fn spec(self) -> Option<EngineSpec> {
        let size = f64::from(self.cylinders()) / 4.0;
        let governor = Governor::placed(IDLE * PI / 30.0, 0.0, 1.6 * size, 600.0 * size, 6.0);
        let mut spec = four_five(Some(governor))?;
        spec.geometry.cylinders = usize::try_from(self.cylinders()).ok()?;
        spec.balance_shafts = self == Self::FourShafts;
        spec.inertia *= size;
        let air = &mut spec.air;
        air.filter /= size * size;
        air.intercooler_loss /= size * size;
        for v in [&mut air.boost_volume, &mut air.intake_volume, &mut air.exhaust_volume] {
            *v *= size;
        }
        if let Some(t) = air.turbo.as_mut() {
            let wide = libm::sqrt(size);
            t.compressor = kn_engine::air::Compressor::typical(0.053 * wide);
            t.rotor = kn_engine::air::Rotor::scaled(0.053 * wide);
            t.turbine.diameter *= wide;
            t.turbine.area *= size;
            t.turbine.wastegate *= size;
        }
        Some(spec)
    }
}

/// What state its mounts are in.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mounts {
    /// How many years they have been in.
    pub years: f64,
    /// Whether the first of them, at the front on the right, has torn.
    pub torn: bool,
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MountedReading {
    /// Time since the bench was built, s.
    pub time: f64,
    /// Crank speed, rpm.
    pub rpm: f64,
    /// Whether the starter turns it, and whether its fuel is on.
    pub cranking: bool,
    /// Whether the fuel is on.
    pub running: bool,
    /// The dynamometer's torque, N·m.
    pub load: f64,
    /// The block's lean about its crank now, rad (positive with the crank's turning), and its mean over the last
    /// half second.
    pub roll: f64,
    /// Its mean.
    pub mean_roll: f64,
    /// Half the span its lean swung through over the last half second, rad.
    pub rock: f64,
    /// The pistons' unbalanced vertical force's greatest over the last half second, N.
    pub shaking: f64,
    /// Half the span of the vertical force the mounts passed the floor over it, N.
    pub passed: f64,
    /// How many of the mounts' axes are on their snubbers.
    pub snubbed: usize,
}

/// The least and greatest of a value over a window, and its mean.
#[derive(Clone, Copy, Debug)]
struct Span {
    least: f64,
    most: f64,
    sum: f64,
    count: f64,
}

impl Span {
    const NEW: Self = Self { least: f64::INFINITY, most: f64::NEG_INFINITY, sum: 0.0, count: 0.0 };

    fn take(&mut self, x: f64) {
        self.least = self.least.min(x);
        self.most = self.most.max(x);
        self.sum += x;
        self.count += 1.0;
    }

    fn half(&self) -> f64 {
        0.5 * (self.most - self.least).max(0.0)
    }

    fn mean(&self) -> f64 {
        if self.count > 0.0 { self.sum / self.count } else { 0.0 }
    }
}

/// The engine on its mounts.
pub struct MountedEngine {
    build: Build,
    heave: f64,
    mounts: Mounts,
    world: World,
    engine: Engine,
    block: EngineBlock,
    rotor: BodyId,
    crank: JointId,
    mounting: JointId,
    /// The mounts' stiffness in roll about the crank's axis, N·m/rad.
    stiffness: f64,
    cranking: bool,
    fuel: bool,
    load: f64,
    time: f64,
    /// The lean, the shaking and the passed force over the window under way.
    window: [Span; 3],
    reading: MountedReading,
}

fn add(world: &mut World, mass: f64, inertia: [f64; 3], size: DVec3, pose: Pose) -> Option<BodyId> {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let id = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).ok()?;
    world.set_group(id, 1);
    Some(id)
}

impl MountedEngine {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// `build` on mounts that heave it at `heave` Hz, warm and at rest. `None` if a part cannot be built.
    #[must_use]
    pub fn new(build: Build, heave: f64) -> Option<Self> {
        Self::on(build, heave, Mounts::default())
    }

    /// The same on mounts in the state `state`.
    #[must_use]
    pub fn on(build: Build, heave: f64, state: Mounts) -> Option<Self> {
        let spec = build.spec()?;
        let n = f64::from(build.cylinders());
        let (each, [breadth, height], ends) = BLOCK;
        let (mass, length) = (each * n, n * spec.geometry.spacing() + ends);
        let square = |a: f64, b: f64| mass * (a * a + b * b) / 12.0;
        let inertia = [square(breadth, height), square(length, breadth), square(length, height)];
        let polar = spec.inertia;
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let floor = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * -1.0));
        let floor = world.add_body(&floor).ok()?;
        world.set_group(floor, 1);
        let body = add(&mut world, mass, inertia, DVec3::new(length, height, breadth), Pose::IDENTITY)?;
        let omega = TAU * heave;
        let k = mass * omega * omega / 4.0;
        let [y, z] = MOUNTS;
        let mounts: Vec<Mount> = [(1.0, z), (1.0, -z), (-1.0, z), (-1.0, -z)]
            .map(|(end, z)| {
                let at = DVec3::new(end * 0.4 * length, y + 1.0, z);
                let mut rubber =
                    RubberMount::new(NewtonsPerMeter::new(k), CubicMeters::new(RUBBER.0), Meters::new(RUBBER.1));
                let hours = Seconds::new(state.years * ROOM.1 * 3600.0);
                rubber.heat(hours, Kelvin::from_celsius(ROOM.0).unwrap_or(Kelvin::STANDARD_AMBIENT));
                if state.torn && end > 0.0 && z > 0.0 {
                    rubber.tear();
                }
                let now = rubber.stiffness();
                Mount::rubber(at, now, now * SHEAR, LOSS, omega)
                    .with_snubber(Meters::new(SNUB.0), NewtonsPerMeter::new(SNUB.1 * k))
            })
            .to_vec();
        let mounting = world.add_mounting(floor, body, &Mounting::new(&mounts)?).ok()?;
        let at = DVec3::Y * -CRANK_BELOW;
        let rotor =
            add(&mut world, 15.0 * n, [polar, 2.0 * polar, 2.0 * polar], DVec3::new(length, 0.2, 0.2), Pose::at(at))?;
        let hinge = JointDesc::new(JointKind::Hinge { limits: None }, at, DVec3::ZERO, DVec3::X);
        let crank = world.add_joint(body, rotor, &hinge).ok()?;
        Some(Self {
            build,
            heave,
            mounts: state,
            engine: Engine::new(spec, 0.3, 101_325.0, 293.15, 363.15).ok()?,
            world,
            block: EngineBlock { body, crank: Pose::at(at) },
            rotor,
            crank,
            mounting,
            stiffness: 4.0 * k * z * z,
            cranking: false,
            fuel: false,
            load: 0.0,
            time: 0.0,
            window: [Span::NEW; 3],
            reading: MountedReading::default(),
        })
    }

    /// Which engine it is.
    #[must_use]
    pub const fn build(&self) -> Build {
        self.build
    }

    /// The frequency its mounts heave it at, Hz.
    #[must_use]
    pub const fn heave(&self) -> f64 {
        self.heave
    }

    /// The state its mounts are in.
    #[must_use]
    pub const fn mounts(&self) -> Mounts {
        self.mounts
    }

    /// The mounts' stiffness in roll, new, about their own centre, level with them, N·m/rad.
    #[must_use]
    pub const fn roll_stiffness(&self) -> f64 {
        self.stiffness
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> MountedReading {
        self.reading
    }

    /// The block's place and turn.
    #[must_use]
    pub fn pose(&self) -> Pose {
        self.world.pose(self.block.body).unwrap_or(Pose::IDENTITY)
    }

    /// Turns the key: starts it from rest, or cuts its fuel.
    pub fn key(&mut self) {
        self.fuel = !self.fuel;
        self.cranking = self.fuel;
    }

    /// Opens the hand throttle, or shuts it to idle.
    pub fn throttle(&mut self, open: bool) {
        if let Some(g) = self.engine.governor.as_mut() {
            g.setpoint = if open { FAST } else { IDLE } * PI / 30.0;
        }
    }

    /// Whether the hand throttle is open.
    #[must_use]
    pub fn open(&self) -> bool {
        self.engine.governor.is_some_and(|g| g.setpoint > 1.5 * IDLE * PI / 30.0)
    }

    /// The dynamometer's torque asked for, N·m.
    #[must_use]
    pub const fn load(&self) -> f64 {
        self.load
    }

    /// Sets the dynamometer's torque, N·m.
    pub fn set_load(&mut self, load: f64) {
        self.load = load.max(0.0);
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, omega) = match self.world.joint_motion(self.crank) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => (0.0, 0.0),
        };
        if omega > RELEASE {
            self.cranking = false;
        }
        let mut inputs = Inputs::warm(theta + 0.3, omega, DT, 0.0);
        inputs.fuel_on = self.fuel;
        let out = self.engine.step(&inputs);
        let (stall, free) = STARTER;
        let stall = stall * f64::from(self.build.cylinders());
        let (start, slope) = if self.cranking { (stall, stall / free) } else { (0.0, 0.0) };
        self.world.set_joint_drive(
            self.crank,
            Drive::Torque {
                torque: NewtonMeters::new(out.torque + start),
                damping: NewtonMeterSecondsPerRadian::new(out.damping + slope),
            },
        );
        self.block.shake(&mut self.world, &out.reaction);
        // The dynamometer takes its torque up over the first 40 rad/s, as an eddy-current one does.
        let held = self.load * (omega / 40.0).clamp(0.0, 1.0);
        if let Some(pose) = self.world.pose(self.rotor) {
            let arm = DVec3::Z * 0.5;
            self.world.apply_force(self.rotor, DVec3::Y * held, pose.position + arm);
            self.world.apply_force(self.rotor, DVec3::Y * -held, pose.position - arm);
        }
        self.world.step();
        self.time += DT;
        self.read(omega, held, out.reaction.vertical);
    }

    fn read(&mut self, omega: f64, held: f64, shaking: f64) {
        let forces = self.world.mount_forces(self.mounting);
        let roll = kn_math::rotation_vector(self.pose().rotation).x;
        let passed: f64 = forces.iter().map(|f| f.force.y).sum();
        for (span, x) in self.window.iter_mut().zip([roll, shaking, passed]) {
            span.take(x);
        }
        let r = &mut self.reading;
        (r.time, r.rpm, r.load, r.roll) = (self.time, omega * 30.0 / PI, held, roll);
        (r.cranking, r.running) = (self.cranking, self.fuel);
        r.snubbed = forces.iter().flat_map(|f| f.stretch.to_array()).filter(|x| x.abs() > SNUB.0).count();
        let [lean, shook, through] = &self.window;
        if lean.count * DT >= WINDOW {
            (r.mean_roll, r.rock) = (lean.mean(), lean.half());
            (r.shaking, r.passed) = (shook.half(), through.half());
            self.window = [Span::NEW; 3];
        }
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
