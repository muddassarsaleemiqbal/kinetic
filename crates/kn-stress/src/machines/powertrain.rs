//! An engine and the way from it to a vehicle's four wheels (plan 1.19): a diesel ([`Motor`]) on its governor, a torque
//! converter, a powershift box, a transfer case that drives both axles at one speed, as a part-time 4×4's and a
//! tractor's do, and an open differential in each axle. Every shaft is a body on a hinge in the chassis, so the
//! engine's torque rocks it; every clutch is a row of the world's own solve (`kn-couple-machines`'s `DrivelineLink`).
//!
//! C1's pickups, C4's tractors and T6's trucks were driven by a stiff motor in each hub until this existed. A driver
//! still asks for a speed; now it is a hand on the governor's lever ([`Powertrain::before`]).

use kn_couple::apply;
use kn_couple_machines::DrivelineLink;
use kn_drivetrain::clutch::{ClutchSpec, WetSpec};
use kn_drivetrain::converter::{Converter, ConverterLaw};
use kn_drivetrain::differential::{Bias, Differential};
use kn_drivetrain::gearbox::{Powershift, PowershiftSpec};
use kn_drivetrain::retarder::{Retarder, RetarderLaw};
use kn_drivetrain::{Driveline, Handle, Shaft};
use kn_engine::engine::{Engine, Inputs, Outputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose, Shape, World,
};
use kn_storage::tank::TankSpec;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMeters, RadiansPerSecond, Seconds, SquareMeters};

use super::plumbed::Plumbed;
use super::specs::{four_five, six_seven, ten_four};
use super::tractor::box_spec;
use crate::Coupled;
use crate::save::part;

/// The 4.5 L engine's rated speed and either's idle, rad/s (2,200 and 800 rpm).
pub const RATED: f64 = 2200.0 * core::f64::consts::PI / 30.0;
const IDLE: f64 = 800.0 * core::f64::consts::PI / 30.0;
/// The crank with its flywheel, the converter's turbine and the box's inner shafts, its output, and an axle's carrier,
/// kg m² (as `field`'s tractor has them).
const CRANK: f64 = 3.0;
const INNER: f64 = 0.1;
const OUTER: f64 = 0.5;
/// How hard the driver's hand moves the lever for a speed missed: at once, and each second it stays missed.
const HAND: [f64; 2] = [1.0, 0.25];
/// The share of the speed asked within which the hand trims it slowly: farther off, as when pulling away, the driver waits
/// for the machine to come up instead of winding the lever on, and does not run past.
const TRIMS: f64 = 0.2;
/// How long the box's controller takes to know the torque it is given, s (as `field`'s).
const KNOWN: f64 = 0.1;

/// A 24 V starter as the crank has it, geared down to it: its stall torque, N·m, and the speed it turns at with no load, rad/s (some 6 kW at
/// its best); and the share of the idle speed from which the engine runs by itself.
const STARTER: (f64, f64) = (900.0, 27.0);
const CAUGHT: f64 = 0.75;

/// Which engine turns it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Motor {
    /// MECH-05's 4.5 L diesel, rated at 2,200 rpm.
    Four,
    /// A 6.7 L six (`specs::six_seven`), rated at 2,000 rpm: a wheel loader's.
    Middle,
    /// The 10.4 L six (`specs::ten_four`), rated at 1,900 rpm.
    Six,
    /// The same in an articulated hauler, behind a box of its own.
    Hauler,
}

impl Motor {
    /// Its rated speed, rad/s.
    #[must_use]
    pub const fn rated(self) -> f64 {
        match self {
            Self::Four => RATED,
            Self::Middle => 2000.0 * core::f64::consts::PI / 30.0,
            Self::Six | Self::Hauler => 1900.0 * core::f64::consts::PI / 30.0,
        }
    }

    /// The air it draws at its rating, kg/s: the six twice the four's
    /// (`specs::ten_four`).
    const fn air(self) -> f64 {
        match self {
            Self::Four => 0.17,
            Self::Middle => 0.23,
            Self::Six | Self::Hauler => 0.34,
        }
    }

    /// Its crank's inertia with its flywheel, kg m², and its converter's size, m: one that takes the engine's rated torque
    /// near its rated speed (`T = λ ρ ω² D⁵`).
    const fn sizes(self) -> (f64, f64) {
        match self {
            Self::Four => (CRANK, 0.3),
            Self::Middle => (1.3 * CRANK, 0.335),
            Self::Six | Self::Hauler => (2.0 * CRANK, 0.38),
        }
    }

    /// The box behind it: the 100 kW tractor's (`tractor::box_spec`); or its gears with packs for the six's torque, whose
    /// middle shaft takes 4 kN m as the truck pulls away in its lowest range: 14 faces of 0.3 m, held to 5 kN m. A hauler's has six speeds spaced as
    /// ZF's six-speed Ecomat's, 3.43, 2.01, 1.42, 1, 0.83 and 0.59 to one, here all over a last gear of 9.33 so that its shafts take no more.
    fn transmission(self) -> PowershiftSpec {
        // A converter in front of it takes up the launch, so its packs need not.
        let small = PowershiftSpec { engage: Seconds::new(0.0), ..box_spec() };
        match self {
            Self::Four => small,
            Self::Middle | Self::Six | Self::Hauler => PowershiftSpec {
                pack: WetSpec {
                    plates: ClutchSpec {
                        faces: 14.0,
                        outer: Meters::new(0.15),
                        inner: Meters::new(0.11),
                        ..small.pack.plates
                    },
                    piston: SquareMeters::new(0.025),
                    ..small.pack
                },
                capacity: NewtonMeters::new(5000.0),
                group: if self == Self::Hauler { HAULER.0.to_vec() } else { small.group },
                range: if self == Self::Hauler { vec![HAULER.1] } else { small.range },
                ..small
            },
        }
    }

    /// Its engine, idling on its governor and warm.
    fn engine(self) -> Option<Engine> {
        let (crank, _) = self.sizes();
        let spec = match self {
            Self::Four => four_five(Some(Governor::placed(IDLE, 0.0, crank, 600.0, 6.0))),
            Self::Middle => six_seven(Some(Governor::placed(IDLE, 0.0, crank, 900.0, 6.0))),
            Self::Six | Self::Hauler => ten_four(Some(Governor::placed(IDLE, 0.0, crank, 1400.0, 6.0))),
        };
        Engine::new(spec?, 0.0, 101_325.0, 293.15, 363.15).ok()
    }
}

/// A hauler's box: its six groups and its range.
pub const HAULER: ([f64; 6], f64) = ([1.5, 0.88, 0.62, 0.437, 0.363, 0.258], 9.33);

/// A powertrain's gears.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gears {
    /// The engine.
    pub motor: Motor,
    /// The box's group and range, from 0.
    pub gear: (usize, usize),
    /// The final drives, the box's output over the axles' carriers: the rear, then the front.
    pub finals: [f64; 2],
    /// The wheels' radii, m: the rear, then the front.
    pub radii: [f64; 2],
    /// Whether the differentials are locked.
    pub locked: bool,
}

/// What a powertrain is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Power {
    /// The engine's speed, rad/s.
    pub engine: f64,
    /// The converter's turbine's speed, rad/s, and its torque over the last tenth of a second, N m.
    pub turbine: (f64, f64),
    /// Each axle's carrier's speed ahead, rad/s, and the torque on it, N m: the rear, then the front.
    pub axles: [(f64, f64); 2],
}

impl Power {
    /// The power into the box and out at the axles, W.
    #[must_use]
    pub fn powers(&self) -> [f64; 2] {
        [self.turbine.0 * self.turbine.1, self.axles.iter().map(|a| a.0 * a.1).sum()]
    }
}

/// An engine, a converter, a box, a transfer case and two axles.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Powertrain {
    /// Its driveline, saved on its own ([`Powertrain::save`]).
    #[serde(skip)]
    line: Driveline,
    link: Option<DrivelineLink>,
    joints: Vec<JointId>,
    engine: Engine,
    /// The engine's crank, the converter's turbine and the axles' carriers.
    crank: Shaft,
    turbine: Shaft,
    /// The box's output, which the shafts to both axles turn with.
    output: Shaft,
    carriers: [Shaft; 2],
    /// A bogie's third axle, driven with the rear one ([`Self::six`]): its carrier and its differential.
    #[serde(default)]
    third: Option<(Shaft, Handle<Differential>)>,
    /// A retarder on the box's output ([`Self::retarder`]).
    #[serde(default)]
    retarder: Option<Handle<Retarder>>,
    gearbox: Handle<Powershift>,
    converter: Handle<Converter>,
    axles: [Handle<Differential>; 2],
    gears: Gears,
    known: f64,
    /// What the driver's hand has added to the lever for the speed missed so far, m/s.
    trim: f64,
    /// What the pumps on its crank take from it: a torque along its turning and its fall with speed, N·m and N·m·s.
    #[serde(default)]
    pumps: (f64, f64),
    /// Whether its fuel is shut off, and whether its starter turns it ([`Self::key`]).
    #[serde(default)]
    off: bool,
    #[serde(default)]
    starting: bool,
    /// The least speed asked of its engine, rad/s ([`Self::rev`]).
    revs: f64,
    chassis: BodyId,
    /// The engine's circuits and its tank, where it carries them ([`Powertrain::plumbed`]), saved on their own.
    #[serde(skip)]
    room: Option<Box<Plumbed>>,
}

impl Powertrain {
    /// A powertrain in `chassis`, its shafts in collision group `group`, turning its wheels' `hubs` (rear
    /// left, rear right, front left, front right; each hinge about the vehicle's `z`, so a wheel rolling ahead turns
    /// backward on it) through `gears`, built running as the vehicle rolls ahead at `speed`, m/s. `None` for a part the world refuses.
    #[must_use]
    pub fn new(
        world: &mut World,
        (chassis, group): (BodyId, u32),
        hubs: [JointId; 4],
        gears: Gears,
        speed: f64,
    ) -> Option<Self> {
        let [rl, rr, fl, fr] = hubs;
        Self::laid(world, (chassis, group), &[[rl, rr], [fl, fr]], (gears, None), speed)
    }

    /// The same for six wheels, as an articulated truck's: `hubs` are its bogie's leading axle's, its front axle's and its bogie's trailing
    /// axle's, left and right each. An open differential in its transfer case gives the front axle the share `front` of the torque and lets it run
    /// at its own speed; the bogie's two axles share a shaft.
    #[must_use]
    pub fn six(
        world: &mut World,
        chassis: (BodyId, u32),
        hubs: [[JointId; 2]; 3],
        (gears, front): (Gears, f64),
        speed: f64,
    ) -> Option<Self> {
        Self::laid(world, chassis, &hubs, (gears, Some(front)), speed)
    }

    /// [`Self::new`] and [`Self::six`]: two or three axles of `hubs`, the front one's `share` of the torque where a differential parts it.
    fn laid(
        world: &mut World,
        (chassis, group): (BodyId, u32),
        hubs: &[[JointId; 2]],
        (gears, share): (Gears, Option<f64>),
        speed: f64,
    ) -> Option<Self> {
        let spec = gears.motor.transmission();
        let (g, r) = (spec.group.get(gears.gear.0).copied()?, spec.range.get(gears.gear.1).copied()?);
        let [rear, front] = [0, 1].map(|k| -> Option<f64> {
            let radius = gears.radii.get(k).copied()?;
            (radius > 0.0).then(|| speed / radius)
        });
        let (rear, front) = (rear?, front?);
        let out = rear * gears.finals[0];
        let turbine = out * g * r;
        let mut line = Driveline::new();
        let mut joints = Vec::new();
        // The box's shafts turn ahead about `−z`; the axles' carriers, as the hubs, backward about `z`.
        let mut shaft = |world: &mut World, line: &mut Driveline, inertia: f64, (axis, rate): (DVec3, f64)| {
            let along = -0.5 + 0.15 * f64::from(u32::try_from(joints.len()).unwrap_or(0));
            joints.push(hinged(world, (chassis, group), DVec3::new(along, 0.0, 0.0), inertia, (axis, rate))?);
            Some(line.shaft())
        };
        let (ahead, back) = (-DVec3::Z, DVec3::Z);
        let (inertia, size) = gears.motor.sizes();
        let crank = shaft(world, &mut line, inertia, (ahead, (turbine / 0.9).max(IDLE)))?;
        let input = shaft(world, &mut line, INNER, (ahead, turbine))?;
        let middle = shaft(world, &mut line, INNER, (ahead, turbine))?;
        let inner = shaft(world, &mut line, INNER, (ahead, turbine / g))?;
        let output = shaft(world, &mut line, OUTER, (ahead, out))?;
        let carriers =
            [shaft(world, &mut line, OUTER, (back, -rear))?, shaft(world, &mut line, OUTER, (back, -front))?];
        let last = if hubs.len() > 2 { Some(shaft(world, &mut line, OUTER, (back, -rear))?) } else { None };
        joints.extend(hubs.iter().flatten());
        let wheels: Vec<(Shaft, Shaft)> = hubs.iter().map(|_| (line.shaft(), line.shaft())).collect();
        let law = ConverterLaw::new(size, 860.0, 0.0044, 2.2, 0.85)?;
        let converter = Converter::new(&mut line, crank, input, law);
        let converter = line.add(converter);
        let mut gearbox = Powershift::new(&mut line, [input, middle, inner, output], spec);
        gearbox.shift_group(gears.gear.0);
        gearbox.set_range(gears.gear.1);
        let gearbox = line.add(gearbox);
        let ([c0, c1], [f0, f1]) = (carriers, gears.finals);
        match share {
            Some(front) => line.couple(&[(output, 1.0), (c0, (1.0 - front) * f0), (c1, front * f1)]),
            None => {
                line.couple(&[(output, 1.0), (c0, f0)]);
                line.couple(&[(output, 1.0), (c1, f1)])
            }
        };
        if let Some(c2) = last {
            line.couple(&[(c0, 1.0), (c2, -1.0)]);
        }
        let axle = |line: &mut Driveline, carrier, pair| {
            let mut d = Differential::new(line, carrier, pair, Bias::Open);
            d.set_locked(gears.locked);
            line.add(d)
        };
        let axles = [axle(&mut line, c0, *wheels.first()?), axle(&mut line, c1, *wheels.get(1)?)];
        let third = last.zip(wheels.get(2)).map(|(c2, &pair)| (c2, axle(&mut line, c2, pair)));
        let engine = gears.motor.engine()?;
        let (known, trim) = (0.0, 0.0);
        Some(Self {
            line,
            link: None,
            joints,
            engine,
            crank,
            turbine: input,
            output,
            carriers,
            third,
            retarder: None,
            gearbox,
            converter,
            axles,
            gears,
            known,
            trim,
            pumps: (0.0, 0.0),
            off: false,
            starting: false,
            revs: 0.0,
            chassis,
            room: None,
        })
    }

    /// The same powertrain with its engine living on its own circuits and on `litres` of fuel in `tank`, warm and idling.
    /// `None` if they cannot be laid.
    #[must_use]
    pub fn plumbed(mut self, tank: TankSpec, litres: f64) -> Option<Self> {
        let motor = self.gears.motor;
        let room = Plumbed::new(self.chassis, &self.engine, (motor.air(), motor.rated(), IDLE), (tank, litres))?;
        self.room = Some(Box::new(room));
        Some(self)
    }

    /// The same with a hydrodynamic retarder on its box's output that brakes it with `rated` N·m from `speed` rad/s on. Its heat goes into the
    /// engine's water, where the engine has any.
    #[must_use]
    pub fn retarder(mut self, rated: f64, speed: f64) -> Self {
        let law = RetarderLaw::hydrodynamic(NewtonMeters::new(rated), RadiansPerSecond::new(speed));
        self.retarder = Some(self.line.add(Retarder::new(self.output, law)));
        self
    }

    /// How full its retarder is, 0 to 1, from the next step on.
    pub fn retard(&mut self, control: f64) {
        if let Some(r) = self.retarder.and_then(|r| self.line.get_mut(r)) {
            r.set(control);
        }
    }

    /// Its retarder's torque on the box's output, N·m, and the heat it makes, W.
    #[must_use]
    pub fn retards(&self) -> (f64, f64) {
        self.retarder
            .and_then(|r| self.line.get(r))
            .map_or((0.0, 0.0), |r| (r.torque().value().abs(), r.heat_rate().value()))
    }

    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// Its engine and its circuits, to break and to read.
    pub fn engine_and_room(&mut self) -> (&mut Engine, Option<&mut Plumbed>) {
        (&mut self.engine, self.room.as_deref_mut())
    }

    /// The engine's step, on its circuits where it carries them.
    fn burn(&mut self, world: &World, (theta, omega): (f64, f64), h: f64) -> Outputs {
        let heat = self.retards().1;
        match &mut self.room {
            Some(room) => room.step(world, &mut self.engine, ((theta, omega), heat), (self.off, h)),
            None => {
                let i = Inputs { fuel_on: !self.off, ..Inputs::warm(theta, omega, h, 1.0) };
                self.engine.step(&i)
            }
        }
    }

    /// Shuts its fuel off, or turns the key again: its starter then turns it until it runs by itself.
    pub const fn key(&mut self, on: bool) {
        if on && self.off {
            self.starting = true;
        }
        self.off = !on;
    }

    /// What its starter gives its crank at `omega`: a torque and its fall with speed, N·m and N·m·s.
    fn starter(&mut self, omega: f64) -> (f64, f64) {
        self.starting &= !self.off && omega < CAUGHT * IDLE;
        let (stall, free) = STARTER;
        if self.starting && omega < free { (stall, stall / free) } else { (0.0, 0.0) }
    }

    /// A shaft's angle and rate about its hinge.
    fn motion(&self, world: &World, s: Shaft) -> (f64, f64) {
        match self.joints.get(s.index()).and_then(|&j| world.joint_motion(j)) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => (0.0, 0.0),
        }
    }

    /// Before the world's step of `h`: the driver's hand on the governor's lever for the speed `want`, m/s, the vehicle
    /// going at `going` (both the way the box is set) (`None` lets the engine idle, the driver's foot on the brake), the engine's step, and the
    /// driveline's rows.
    pub fn before(&mut self, world: &mut World, want: Option<f64>, going: f64, h: f64) {
        if self.link.is_none() {
            self.link = DrivelineLink::new(world, &mut self.line, &self.joints).ok();
        }
        let ratio = self.line.get(self.gearbox).map_or(1.0, |b| b.ratio().abs()) * self.gears.finals[0];
        let lever = want.map_or(0.0, |v| {
            let miss = v - going;
            let [now, slowly] = HAND;
            if miss.abs() < TRIMS * v.abs() {
                self.trim = (self.trim + slowly * miss * h).clamp(-0.5 * v.abs(), 2.0 * v.abs());
            }
            (v + now * miss + self.trim) * ratio / self.gears.radii[0]
        });
        if want.is_none() {
            self.trim = 0.0;
        }
        if let Some(g) = self.engine.governor.as_mut() {
            g.setpoint = lever.max(self.revs).clamp(IDLE, 1.05 * self.gears.motor.rated());
        }
        let (theta, omega) = self.motion(world, self.crank);
        let out = self.burn(world, (theta, omega), h);
        let torque = self.line.get(self.converter).map_or(0.0, |c| c.turbine_torque().value().abs());
        if torque.is_finite() {
            self.known += (torque - self.known) * h / KNOWN;
        }
        let starter = self.starter(omega);
        self.line.apply(self.crank, out.torque + self.pumps.0 + starter.0, out.damping + self.pumps.1 + starter.1);
        if let Some(b) = self.line.get_mut(self.gearbox) {
            b.set_input_torque(NewtonMeters::new(self.known));
        }
        if let Some(l) = &mut self.link {
            l.before(world, &mut self.line);
        }
    }

    /// The crank's hinge, for the pumps on it ([`Self::pumped`]).
    #[must_use]
    pub fn shaft(&self) -> Option<JointId> {
        self.joints.get(self.crank.index()).copied()
    }

    /// The gearbox's output's hinge, for a brake on it.
    #[must_use]
    pub fn drives(&self) -> Option<JointId> {
        self.joints.get(self.output.index()).copied()
    }

    /// Solves the oil `nets` whose pumps its crank turns over a step of `h`: every drive goes onto its joint, and what the pumps take together
    /// onto the crank.
    pub fn pumped(&mut self, world: &mut World, nets: &mut [&mut Coupled<f64>], h: f64) {
        let (crank, mut pumps) = (self.shaft(), (0.0, 0.0));
        for c in nets {
            c.prepare(world);
            c.sense(world);
            let mut lines = Vec::new();
            if c.solve(h) {
                c.drive(&mut lines);
                c.couple(world, &mut lines);
            }
            for l in lines.iter().filter(|l| Some(l.joint) == crank) {
                pumps = (pumps.0 + l.effort, pumps.1 + l.damping);
            }
            lines.retain(|l| Some(l.joint) != crank);
            apply(world, &lines);
        }
        self.pumps = pumps;
    }

    /// Its engine's water, K, where it has any.
    #[must_use]
    pub fn water(&self) -> Option<f64> {
        self.room.as_ref().map(|r| r.room.cooling.coolant(&r.room.net))
    }

    /// Puts the box in its group `group`, from 0, under power.
    pub fn shift(&mut self, group: usize) {
        if let Some(b) = self.line.get_mut(self.gearbox) {
            b.shift_group(group);
        }
    }

    /// Puts the box in reverse or ahead; it stays in its lowest range either way once it has reversed.
    pub fn reverse(&mut self, reverse: bool) {
        if let Some(b) = self.line.get_mut(self.gearbox) {
            b.set_reverse(reverse);
        }
    }

    /// Lets the box go into neutral (`true`) or takes it up again.
    pub fn declutch(&mut self, open: bool) {
        if let Some(b) = self.line.get_mut(self.gearbox) {
            b.set_neutral(open);
        }
    }

    /// Asks at least this `share` of its rated speed of the engine, whatever the speed wanted on the ground: for the pumps on its crank.
    pub const fn rev(&mut self, share: f64) {
        self.revs = share * self.gears.motor.rated();
    }

    /// Whether the box is in reverse.
    #[must_use]
    pub fn reversing(&self) -> bool {
        self.line.get(self.gearbox).is_some_and(|b| b.gear()[0] == 1)
    }

    /// Locks or frees both axles' differentials.
    pub fn lock(&mut self, locked: bool) {
        for a in self.axles.into_iter().chain(self.third.map(|(_, d)| d)) {
            if let Some(d) = self.line.get_mut(a) {
                d.set_locked(locked);
            }
        }
    }

    /// After the world's step: the driveline read back.
    pub fn after(&mut self, world: &World) {
        if let Some(l) = &mut self.link {
            l.after(world, &mut self.line);
        }
    }

    /// The bodies of its shafts, crank to carriers, which turn inside the chassis.
    #[must_use]
    pub fn shafts(&self, world: &World) -> Vec<BodyId> {
        let own = self.joints.len().saturating_sub(if self.third.is_some() { 6 } else { 4 });
        self.joints.iter().take(own).filter_map(|&j| Some(world.joint_bodies(j)?.1)).collect()
    }

    /// How far its crank and its shafts to the axles have turned, rad, and how fast they do, rad/s, for a drawing.
    #[must_use]
    pub fn turns(&self, world: &World) -> [(f64, f64); 2] {
        [self.crank, self.output].map(|s| self.motion(world, s))
    }

    /// What it is doing.
    #[must_use]
    pub fn read(&self, world: &World) -> Power {
        let [rear, front] = [0, 1].map(|k| {
            let speed = self.carriers.get(k).map_or(0.0, |&c| -self.motion(world, c).1);
            let torque = self.axles.get(k).and_then(|&a| self.line.get(a)).map_or(0.0, |d| d.carrier_torque().value());
            (speed, torque)
        });
        let speed = |s: Shaft| self.motion(world, s).1;
        Power { engine: speed(self.crank), turbine: (speed(self.turbine), self.known), axles: [rear, front] }
    }

    /// Its save: its own state and its driveline's.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let line = self.line.save().map_err(|e| format!("saving a powertrain's driveline: {e}"))?;
        let room = self.room.as_ref().map(|r| r.save()).transpose()?;
        part::write(&(self, line, room), "a powertrain")
    }

    /// Reads [`Self::save`]'s bytes back into a powertrain built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (saved, line, circuits): (Self, Vec<u8>, Option<Vec<u8>>) = part::read(bytes, "a powertrain")?;
        self.line.load(&line).map_err(|e| format!("reading a powertrain's driveline: {e}"))?;
        let line = core::mem::take(&mut self.line);
        let mut room = self.room.take();
        part::same("a powertrain's circuits", circuits.iter().len(), room.iter().len())?;
        if let (Some(room), Some(bytes)) = (&mut room, circuits) {
            room.load(&bytes)?;
        }
        *self = Self { line, room, ..saved };
        Ok(())
    }
}

/// [`Powertrain::save`] of a vehicle's powertrain, where it has one.
///
/// # Errors
///
/// A part that cannot be written.
pub fn saved(power: Option<&Powertrain>) -> Result<Option<Vec<u8>>, String> {
    power.map(Powertrain::save).transpose()
}

/// `power` with what [`saved`] kept of it read back.
///
/// # Errors
///
/// Bytes that are not such a powertrain's save.
pub fn loaded(power: Option<Powertrain>, bytes: Option<Vec<u8>>) -> Result<Option<Powertrain>, String> {
    let (Some(mut p), Some(bytes)) = (power, bytes) else { return Ok(None) };
    p.load(&bytes)?;
    Ok(Some(p))
}

/// A shaft of `inertia` kg m² about `axis`, across `chassis` at `local` in its frame, turning at `rate` about it as the
/// chassis moves, in collision group `group`; its hinge.
fn hinged(
    world: &mut World,
    (chassis, group): (BodyId, u32),
    local: DVec3,
    inertia: f64,
    (axis, rate): (DVec3, f64),
) -> Option<JointId> {
    let pose = world.pose(chassis)?;
    let (velocity, spin) = world.velocity(chassis)?;
    let shape = Shape::Sphere { radius: Meters::new(0.05) };
    let across = KilogramMetersSquared::new(0.5 * inertia + 0.01);
    let inertia = [across, across, KilogramMetersSquared::new(inertia)];
    let props = MassProperties { mass: Kilograms::new(2.0), inertia, volume: shape.volume() };
    let at = Pose::new(pose.transform_point(local), pose.rotation);
    let desc = BodyDesc {
        velocity: velocity + spin.cross(at.position - pose.position),
        angular_velocity: spin + pose.rotation * axis * rate,
        ..BodyDesc::dynamic(shape, Material::STEEL, at).with_mass(props)
    };
    let shaft = world.add_body(&desc).ok()?;
    world.set_group(shaft, group);
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, local, DVec3::ZERO, axis);
    world.add_joint(chassis, shaft, &hinge).ok()
}
