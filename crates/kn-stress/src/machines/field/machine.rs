//! One field tractor in a world: its bodies, its driveline linked to their hinges, its engine and its tyres on the
//! terrain, stepped by its field.

use core::f64::consts::PI;
use std::time::{Duration, Instant};

use kn_couple_machines::{DrivelineLink, IntakeAir};
use kn_couple_traction::GroundTyre;
use kn_couple_weather::WetFilter;
use kn_drivetrain::converter::{Converter, ConverterLaw};
use kn_drivetrain::differential::{Bias, Differential};
use kn_drivetrain::gearbox::Powershift;
use kn_drivetrain::{Driveline, Handle, Shaft};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_physics::{BodyId, Burden, JointId, JointMotion, Notebook, Notes, World};
use kn_terrain::Commit;
use kn_terrain_world::World as Ground;
use kn_tyre::size::{Designation, Generated};
use kn_units::{CubicMetersPerSecond, MetersPerSecond, NewtonMeters, Pascals, Seconds};
use kn_weather_synoptic::Sample;

use super::super::specs::four_five;
use super::super::tractor::box_spec;
use super::build::{self, Frame};
use super::{FieldReading, Plough};
use crate::save::part;

/// The final drive, the box's output over the differential's carrier: a bevel pair and the hubs' planetaries (an
/// estimate of the class, putting group 3, range 2 at 8 km/h at rated speed before slip).
pub const FINAL: f64 = 24.0;
/// The tyres' gauge pressure: 1.6 bar, a ploughing pressure for these sizes at their loads (an estimate within their
/// makers' field tables' 0.8–2.4 bar).
const PRESSURE: f64 = 1.6e5;
/// The outside air its 4.5 L four-stroke draws a radian, m³: half its size a turn at 1.8 times the pressure outside.
const BREATHES: f64 = 4.5e-3 * 1.8 / (4.0 * PI);
/// The torque the box's controller knows settles over this, s (as on the stand, `docs/decisions.md` §310).
const KNOWN: f64 = 0.1;

/// What a field machine is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Kind {
    /// The engine's rated speed, rad/s; its governor's no-load speed 8 % above it on a 7.5 % droop.
    pub rated: f64,
    /// Through DT-02's 300 mm converter (a loader's) or straight onto the box's shuttle pack (a tractor's).
    pub converter: bool,
    /// The group and range it starts in, from 0.
    pub gear: (usize, usize),
    /// Its differential's bias.
    pub bias: Bias,
    /// Whether its differential is locked.
    pub locked: bool,
    /// The implement behind it.
    pub plough: Plough,
}

/// The tyre of `text`.
fn size(text: &str) -> Option<Generated> {
    Generated::from(&Designation::parse(text)?, None)
}

/// A converter for the loader: 300 mm in 860 kg/m³ oil, stall ratio 2.2, coupling point 0.85 (DT-02's).
fn law() -> Option<ConverterLaw> {
    ConverterLaw::new(0.3, 860.0, 0.0044, 2.2, 0.85)
}

/// A field machine.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Machine {
    /// Its driveline, saved on its own ([`Machine::save`]).
    #[serde(skip)]
    line: Driveline,
    link: Option<DrivelineLink>,
    joints: Vec<JointId>,
    engine: Engine,
    crank: Shaft,
    gearbox: Handle<Powershift>,
    converter: Option<Handle<Converter>>,
    diff: Handle<Differential>,
    tyres: Vec<GroundTyre>,
    frame: Frame,
    plough: Plough,
    rear_radius: f64,
    known: f64,
    draft: f64,
    /// The air its engine breathes, once it has been told ([`Machine::breathe`]): a standard day's until then.
    air: Option<IntakeAir>,
    /// Its air filter, as the weather has left it.
    filter: WetFilter,
    /// Its tyres' own time since it was last asked for ([`Machine::take_tyres`]).
    #[serde(skip)]
    treading: Duration,
}

impl Machine {
    /// A machine of `kind` with its rear axle over `at` on the ground, facing `+x` and rolling at its gear's speed less
    /// 10 % slip, its tyres numbered from `id` in the terrain's commits. `None` if a part cannot be built.
    pub fn new(world: &mut World, at: DVec3, kind: Kind, id: u32) -> Option<Self> {
        let (rear, front) = (size("650/65R38 157D")?, size("540/65R28 142D")?);
        let (r0, f0) = (rear.free.value(), front.free.value());
        let bx = box_spec();
        let (g, r) = (bx.group.get(kind.gear.0).copied()?, bx.range.get(kind.gear.1).copied()?);
        let we = 0.98 * kind.rated;
        let wi = if kind.converter { 0.9 * we } else { we };
        let wheel = wi / (g * r * FINAL);
        let speed = 0.9 * wheel * r0;
        let frame = build::frame(world, at, speed, (r0, f0))?;
        let mut line = Driveline::new();
        let mut joints = Vec::new();
        let chassis = frame.chassis;
        let mut shaft = |world: &mut World, line: &mut Driveline, inertia: f64, rate: f64| {
            let local = DVec3::new(0.2 * f64::from(u32::try_from(joints.len()).unwrap_or(0)), 0.0, 0.0);
            joints.push(build::shaft(world, chassis, local, inertia, (rate, speed))?);
            Some(line.shaft())
        };
        // MECH-05's crank and flywheel, the converter's turbine, the box's two inner shafts and its output, the carrier.
        let crank = shaft(world, &mut line, 3.0, we)?;
        let (input, converter) = if kind.converter {
            let turbine = shaft(world, &mut line, 0.1, wi)?;
            let c = Converter::new(&mut line, crank, turbine, law()?);
            (turbine, Some(line.add(c)))
        } else {
            (crank, None)
        };
        let middle = shaft(world, &mut line, 0.1, wi)?;
        let inner = shaft(world, &mut line, 0.1, wi / g)?;
        let output = shaft(world, &mut line, 0.5, wi / (g * r))?;
        let carrier = shaft(world, &mut line, 0.5, wheel)?;
        let [rear_left, rear_right, _, _] = frame.hubs;
        joints.extend([rear_left, rear_right]);
        let (left, right) = (line.shaft(), line.shaft());
        let mut gearbox = Powershift::new(&mut line, [input, middle, inner, output], bx);
        gearbox.shift_group(kind.gear.0);
        gearbox.set_range(kind.gear.1);
        let gearbox = line.add(gearbox);
        line.couple(&[(output, 1.0), (carrier, -FINAL)]);
        let mut diff = Differential::new(&mut line, carrier, (left, right), kind.bias);
        diff.set_locked(kind.locked);
        let diff = line.add(diff);
        let governor = Governor::placed(1.08 * kind.rated, 0.075, 3.0, 600.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let pressure = Pascals::new(PRESSURE);
        let mut tyres = Vec::with_capacity(4);
        for (k, (&wheel, &hub)) in frame.wheels.iter().zip(&frame.hubs).enumerate() {
            let s = if k < 2 { rear } else { front };
            let n = id.checked_add(u32::try_from(k).ok()?)?;
            tyres.push(GroundTyre::new(world, (wheel, hub, n), DVec3::Z, s, pressure).ok()?);
        }
        Some(Self {
            line,
            link: None,
            joints,
            engine,
            crank,
            gearbox,
            converter,
            diff,
            tyres,
            frame,
            plough: kind.plough,
            rear_radius: r0,
            known: 0.0,
            draft: 0.0,
            air: None,
            filter: WetFilter::tractor(),
            treading: Duration::ZERO,
        })
    }

    /// The box, to read.
    #[must_use]
    pub fn gearbox(&self) -> Option<&Powershift> {
        self.line.get(self.gearbox)
    }

    /// The differential, to read.
    #[must_use]
    pub fn differential(&self) -> Option<&Differential> {
        self.line.get(self.diff)
    }

    /// The chassis.
    #[must_use]
    pub const fn chassis(&self) -> BodyId {
        self.frame.chassis
    }

    /// The tyres: rear left, rear right, front left, front right.
    #[must_use]
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The tyres: rear left, rear right, front left, front right.
    pub fn tyres(&self) -> &[GroundTyre] {
        &self.tyres
    }

    /// Steps the group by `by` (+1 up, −1 down) under load, inside 1 to 6, unless a step is under way.
    pub fn shift(&mut self, by: isize) {
        if let Some(b) = self.line.get_mut(self.gearbox) {
            let to = b.gear()[1].checked_add_signed(by).filter(|&t| t < 6);
            if let Some(to) = to
                && !b.shifting()
            {
                b.shift_group(to);
            }
        }
    }

    /// Its plough.
    pub fn set_plough(&mut self, plough: Plough) {
        self.plough = plough;
    }

    /// Its engine breathes `air` from now on.
    pub const fn breathe(&mut self, air: IntakeAir) {
        self.air = Some(air);
    }

    /// `dt` of the weather `sample`: the rain or snow that its engine, at the speed it turns at, draws into its filter.
    pub fn weathered(&mut self, sample: &Sample, world: &World, dt: Seconds) {
        let (_, omega) = self.motion(world, self.crank);
        let flow = CubicMetersPerSecond::new(BREATHES * omega.max(0.0));
        let speed = MetersPerSecond::new(Self::speed_of(world, self.frame.chassis).max(0.0));
        let _ = self.filter.step(sample, flow, speed, dt);
    }

    /// Its air filter.
    #[must_use]
    pub const fn filter(&self) -> &WetFilter {
        &self.filter
    }

    /// A shaft's angle and rate.
    fn motion(&self, world: &World, s: Shaft) -> (f64, f64) {
        match self.joints.get(s.index()).and_then(|&j| world.joint_motion(j)) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => (0.0, 0.0),
        }
    }

    /// `body`'s speed along its heading, m/s.
    fn speed_of(world: &World, body: BodyId) -> f64 {
        let (Some(pose), Some((v, _))) = (world.pose(body), world.velocity(body)) else { return 0.0 };
        v.dot(pose.rotation * DVec3::X)
    }

    /// Before the world's step: the engine's step and its torque, the weight `held` (N) taken off its chassis and the
    /// plough's draft at `lowered` of its depth, the tyres' rows from `ground` and the driveline's rows.
    pub fn before(&mut self, world: &mut World, ground: &Ground, eased: (f64, f64), dt: f64) {
        self.begin(world);
        let notes = self.look(world, ground, eased, dt);
        world.take(notes);
        self.set(world, ground);
    }

    /// The first of [`Self::before`]'s parts, in its turn: its driveline tied to its shafts in the world, once.
    pub fn begin(&mut self, world: &mut World) {
        if self.link.is_none() {
            self.link = DrivelineLink::new(world, &mut self.line, &self.joints).ok();
        }
    }

    /// The second, which many machines do at once: all it works out and all it sets, written down for the world to take, but for a tyre
    /// that wants a row made.
    pub fn look(&mut self, world: &World, ground: &Ground, (held, lowered): (f64, f64), dt: f64) -> Notes {
        let mut notes = Notebook::new(world);
        let (theta, omega) = self.motion(world, self.crank);
        let mut inputs = Inputs::warm(theta, omega, dt, 1.0);
        if let Some(air) = &self.air {
            air.apply(&mut inputs);
        }
        inputs.filter = self.filter.restricts();
        let out = self.engine.step(&inputs);
        let at_input = match self.converter.and_then(|c| self.line.get(c)) {
            Some(c) => c.turbine_torque().value().abs(),
            None => out.torque - out.damping * omega,
        };
        if at_input.is_finite() {
            self.known += (at_input - self.known) * dt / KNOWN;
        }
        self.line.apply(self.crank, out.torque, out.damping);
        if let Some(b) = self.line.get_mut(self.gearbox) {
            b.set_input_torque(NewtonMeters::new(self.known));
        }
        if let Some(pose) = world.pose(self.frame.chassis) {
            notes.apply_force(self.frame.chassis, DVec3::Y * held, pose.position);
        }
        self.draft = self.plough.draft(Self::speed_of(world, self.frame.plough)) * lowered;
        if let Some(pose) = world.pose(self.frame.plough) {
            notes.apply_force(self.frame.plough, pose.rotation * DVec3::X * -self.draft, pose.position);
        }
        let treading = Instant::now();
        let trod = GroundTyre::all_noted(&mut self.tyres, world, ground);
        self.treading += treading.elapsed();
        if let Some(l) = &mut self.link {
            l.sense(world);
            l.solve(&mut self.line, dt);
            l.put(&mut notes, &mut self.line);
        }
        Notes::joined(vec![notes.close(), trod])
    }

    /// The last, in its turn: a tyre that wants a row made has it.
    pub fn set(&mut self, world: &mut World, ground: &Ground) {
        for tyre in &mut self.tyres {
            let _ = tyre.prepare_left(world, ground);
        }
    }

    /// After the world's step: the driveline and the tyres read back, and the ruts the tyres leave on `ground`.
    pub fn after(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        if let Some(l) = &mut self.link {
            l.after(world, &mut self.line);
        }
        let treading = Instant::now();
        let commits = GroundTyre::all_after(&mut self.tyres, world, ground);
        self.treading += treading.elapsed();
        commits
    }

    /// Its tyres' own time since this was last called: the part of its steps that is not its engine and driveline.
    pub(crate) fn take_tyres(&mut self) -> Duration {
        core::mem::take(&mut self.treading)
    }

    /// Its whole weight, N, under `g` m/s².
    #[must_use]
    pub fn weight(g: f64) -> f64 {
        g * (build::CHASSIS + build::PLOUGH + 2.0 * (build::REAR_WHEEL + build::FRONT_WHEEL))
    }

    /// What its instruments show at `time`.
    #[must_use]
    pub fn read(&self, world: &World, time: f64) -> FieldReading {
        let (_, w_eng) = self.motion(world, self.crank);
        let b = self.line.get(self.gearbox);
        let [_, g, r] = b.map_or([0, 0, 0], Powershift::gear);
        let (k, c) = build::hitch_spring();
        let pull = match world.joint_motion(self.frame.hitch) {
            Some(JointMotion::Sliding { travel, rate }) => -(k * travel.value() + c * rate.value()),
            _ => 0.0,
        };
        let speed = Self::speed_of(world, self.frame.chassis);
        let spin = |j: JointId| match world.joint_motion(j) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        };
        let [left, right, _, _] = self.frame.hubs;
        let rolling = 0.5 * (spin(left) + spin(right)) * self.rear_radius;
        let slip = if rolling > 1e-6 { 1.0 - speed / rolling } else { 0.0 };
        let mut loads = [0.0; 4];
        for (l, t) in loads.iter_mut().zip(&self.tyres) {
            *l = t.tyre().load().value();
        }
        let mut sinkage = [0.0; 2];
        for (s, t) in sinkage.iter_mut().zip(&self.tyres) {
            *s = t.sinkage().value();
        }
        FieldReading {
            time,
            speed,
            engine_rpm: w_eng * 30.0 / PI,
            engine_torque: self.known,
            group: g + 1,
            range: r + 1,
            shifting: b.is_some_and(Powershift::shifting),
            pull,
            draft: self.draft,
            slip,
            loads,
            sinkage,
            lateral: world.pose(self.frame.chassis).map_or(0.0, |p| p.position.z),
        }
    }

    /// Its save: its own state and its driveline's.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let line = self.line.save().map_err(|e| format!("saving a driveline: {e}"))?;
        part::write(&(self, line), "a field machine")
    }

    /// Reads [`Self::save`]'s bytes back into a machine of the same kind.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (saved, line): (Self, Vec<u8>) = part::read(bytes, "a field machine")?;
        self.line.load(&line).map_err(|e| format!("reading a driveline: {e}"))?;
        let line = core::mem::take(&mut self.line);
        *self = Self { line, ..saved };
        Ok(())
    }
}
