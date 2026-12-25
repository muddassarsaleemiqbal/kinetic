//! The car's engine and driveline near by (`docs/design/lod-systems.md` §2.1, LOD-13): MECH-05's 4.5 L diesel, cylinder
//! by cylinder, on a crank in the frame, a dry clutch and a synchromesh box to a centre differential and one on each
//! axle, and its coolant warmed by the engine's own heat. Far away its engine's map stands in for all of it
//! ([`kn_lod_systems::StatWorld::drive`]), and it is fitted again, running, as the car comes near.
//!
//! Its driver gives it the torque the statistical driver asks, in the gear that one picks: the clutch opens, the box's
//! cone brings the input shaft to the new gear, and the clutch closes over [`CLOSES`] with the engine brought to meet it.

use kn_couple_lod::{Running, engine_at};
use kn_couple_machines::DrivelineLink;
use kn_couple_traction::Road;
use kn_drivetrain::clutch::{Clutch, ClutchSpec, Stribeck};
use kn_drivetrain::differential::{Bias, Differential};
use kn_drivetrain::gearbox::{Synchro, SynchroBox, SynchroSpec};
use kn_drivetrain::{Driveline, Handle, Shaft};
use kn_engine::engine::Inputs;
use kn_lod_systems::{Archetype, Drawn, StatAgent};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{
    Kelvin, KilogramMetersSquared, Kilograms, Meters, NewtonMeters, Newtons, Radians, RadiansPerSecond, Seconds, Watts,
};

use super::Car;
use crate::DT_COUPLED;
use crate::machines::specs::four_five;

mod keep;
#[cfg(test)]
mod tests;

/// How long the torque its driver hears is a mean over, s: a few of its cycles.
const HEARD: f64 = 0.1;
/// How fast its driver turns the rack by what the torque misses, a share of its whole a second for each N·m.
const TRIM: f64 = 0.004;
/// How long the engine is run up before it is fitted, s.
const RUN_UP: f64 = 6.0;
/// How long at most one that has run before is run on to where the car is now, s.
const SETTLES: f64 = 0.5;
/// A shaft's inertia about its axis past the crank, kg·m², and any shaft's mass, kg.
const SHAFT: (f64, f64) = (0.05, 1.0);
/// Air's temperature, K.
const AIR: f64 = 288.15;
/// The clutch's most torque, N·m, how long its pedal takes to let it in, s, and how long a gear is kept at least, s.
const GRIPS: f64 = 600.0;
const CLOSES: f64 = 0.4;
const KEEPS: f64 = 1.5;
/// The hand on the gear lever, N at the fork.
const HAND: f64 = 1_000.0;
/// The crank's least speed with the clutch in, rad/s, what it idles at with it out, what it is brought to for pulling away,
/// and the rack a rad/s below asks.
const STALLS: f64 = 70.0;
const IDLES: f64 = 85.0;
const LAUNCHES: f64 = 150.0;
const GOVERNS: f64 = 0.01;
/// Over how many rad/s above its idle the clutch is let in as fast as it may be.
const FEELS: f64 = 15.0;

/// Where a change of gear stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
enum Change {
    /// None under way, for so many seconds.
    None(f64),
    /// The clutch out, the box finding its gear.
    Out,
    /// The clutch coming in, so much of it, 0 to 1.
    In(f64),
}

/// The car's engine, driveline and coolant.
pub struct Power {
    line: Line,
    link: DrivelineLink,
    joints: Vec<JointId>,
    bodies: Vec<BodyId>,
    gear: usize,
    change: Change,
    /// The engine; its crank's angle here is where its hinge reads none.
    run: Running,
    /// The mean torque it gives, N·m.
    heard: f64,
    /// Its coolant's temperature.
    coolant: Kelvin,
    /// The fuel left in the tank as it was fitted, and what it had burnt by then, kg.
    fuel: (f64, f64),
}

/// The car's driveline: its shafts and what joins them.
struct Line {
    parts: Driveline,
    /// The crank and the shaft on the centre differential.
    crank: Shaft,
    centre: Shaft,
    clutch: Handle<Clutch>,
    gears: Handle<SynchroBox>,
}

impl Line {
    /// A car of `kind`'s, its clutch in and its box going into `gear`.
    fn new(kind: &Archetype, gear: usize) -> Self {
        let mut line = Driveline::new();
        let [crank, input, centre, front, rear, fl, fr, rl, rr] = core::array::from_fn(|_| line.shaft());
        let mut clutch = Clutch::new(&mut line, crank, Some(input), dry_clutch(kind));
        clutch.set_clamp(clutch.clamp_for(NewtonMeters::new(GRIPS)));
        let mut gears = SynchroBox::new(&mut line, input, centre, synchromesh(kind));
        gears.select(Some(gear), Newtons::new(HAND));
        let (clutch, gears) = (line.add(clutch), line.add(gears));
        for (carrier, sides) in [(centre, (front, rear)), (front, (fl, fr)), (rear, (rl, rr))] {
            let d = Differential::new(&mut line, carrier, sides, Bias::Open);
            line.add(d);
        }
        Self { parts: line, crank, centre, clutch, gears }
    }
}

/// The car's engine run up for the speed `agent` goes at and what its driver asks: the work of a while, done before it is
/// fitted. `None` if it cannot be built or cannot give that.
#[must_use]
pub fn run_up(kind: &Archetype, agent: &StatAgent, drawn: &Drawn) -> Option<Running> {
    let speed = RadiansPerSecond::new((agent.speed.value() / kind.radius.value() * drawn.ratio).max(IDLES));
    engine_at(&four_five(None)?, speed, drawn.engine, Seconds::new(RUN_UP))
}

/// The gear whose overall ratio is nearest `ratio`.
fn nearest(kind: &Archetype, ratio: f64) -> usize {
    let off = |g: &f64| libm::fabs(g - ratio);
    let gears = kind.gears.iter().enumerate();
    gears.min_by(|(_, a), (_, b)| off(a).total_cmp(&off(b))).map_or(0, |(k, _)| k)
}

impl Power {
    /// Fits the engine `run`, run up beforehand ([`run_up`]) or taken out of a car, and its driveline to `car`, in the
    /// gear and at the load its driver asks (`drawn`), brought to its wheels' speed. `None` if a part cannot be built.
    #[must_use]
    pub fn fit(
        car: &mut Car,
        kind: &Archetype,
        mut run: Running,
        (agent, drawn): (&StatAgent, &Drawn),
    ) -> Option<Self> {
        let hubs: Vec<JointId> = car.vehicle.wheels.iter().map(|w| w.hub).collect();
        // The hinges turn about +z: a car rolling along +x turns them backward.
        let wheel = -hubs.iter().map(|&h| turning(&car.world, h).1).sum::<f64>() / 4.0;
        let gear = nearest(kind, drawn.ratio);
        let speed = (wheel * kind.gears.get(gear)?).max(IDLES);
        // Where its turbocharger lags what is asked now, it goes on from what it gives.
        let heard = run.taken_up(RadiansPerSecond::new(speed), drawn.engine, Seconds::new(SETTLES)).value();
        let (mut joints, mut bodies) = (Vec::new(), Vec::new());
        let shafts =
            [(kind.flywheel.value(), speed), (SHAFT.0, speed), (SHAFT.0, wheel), (SHAFT.0, wheel), (SHAFT.0, wheel)];
        for (k, (inertia, rate)) in shafts.into_iter().enumerate() {
            let at = DVec3::X * (0.3 * f64::from(u32::try_from(k).ok()?) - 0.6);
            let (body, joint) = shaft(car, at, inertia, -rate)?;
            bodies.push(body);
            joints.push(joint);
        }
        joints.extend(&hubs);
        let mut line = Line::new(kind, gear);
        let link = DrivelineLink::new(&mut car.world, &mut line.parts, &joints).ok()?;
        let fuel = (agent.fuel.value(), run.engine.books.fuel);
        let coolant = agent.engine;
        let change = Change::None(0.0);
        Some(Self { line, link, joints, bodies, gear, change, run, heard, coolant, fuel })
    }

    /// Its crank's speed, rad/s, and the mean torque it gives, N·m.
    #[must_use]
    pub fn running(&self, car: &Car) -> (f64, f64) {
        (self.crank(&car.world).1, self.heard)
    }

    /// The fuel left and its coolant's temperature, for the car's books ([`kn_lod_systems::StatWorld::keep`]).
    #[must_use]
    pub fn left(&self) -> (Kilograms, Kelvin) {
        (Kilograms::new((self.fuel.0 - (self.run.engine.books.fuel - self.fuel.1)).max(0.0)), self.coolant)
    }

    /// The gear it is in, from 0, and whether the clutch is all in.
    #[must_use]
    pub fn gear(&self) -> (usize, bool) {
        (self.gear, matches!(self.change, Change::None(_)))
    }

    /// Takes it all out of `car`, whose map drives it from now on. The engine is given back, still running.
    pub fn take_out(self, car: &mut Car) -> Running {
        let (angle, _) = self.crank(&car.world);
        for &row in self.link.rows() {
            car.world.remove_external_row(row);
        }
        for body in self.bodies {
            car.world.remove_body(body);
        }
        let mut run = self.run;
        run.angle = angle;
        run
    }

    /// The crank's angle and speed, the way the engine turns it.
    fn crank(&self, world: &World) -> (f64, f64) {
        let (angle, rate) = self.shaft(world, self.line.crank);
        (self.run.angle + angle, rate)
    }

    /// Shaft `s`'s angle and speed, the way the car goes.
    fn shaft(&self, world: &World, s: Shaft) -> (f64, f64) {
        let (angle, rate) = self.joints.get(s.index()).map_or((0.0, 0.0), |&j| turning(world, j));
        (-angle, -rate)
    }

    /// Its driver's hands and feet for a step of `h`: the gear changed to the one `drawn` is in, once it has kept the
    /// last a while, and the rack turned to the torque asked with the clutch in, or to meet the box with it out. `crank`
    /// and `centre` are how fast the crank and the shaft past the box turn.
    fn worked(&mut self, kind: &Archetype, drawn: &Drawn, (crank, centre): (f64, f64), h: f64) {
        let wanted = nearest(kind, drawn.ratio);
        let ratio = kind.gears.get(self.gear).copied().unwrap_or(1.0);
        let full = |c: &Clutch| c.clamp_for(NewtonMeters::new(GRIPS));
        match self.change {
            Change::None(kept) => {
                self.change = Change::None(kept + h);
                if (wanted != self.gear && kept > KEEPS) || crank < STALLS {
                    self.gear = wanted;
                    self.change = Change::Out;
                    if let Some(c) = self.line.parts.get_mut(self.line.clutch) {
                        c.set_clamp(Newtons::new(0.0));
                    }
                    if let Some(b) = self.line.parts.get_mut(self.line.gears) {
                        b.select(Some(wanted), Newtons::new(HAND));
                    }
                }
            }
            Change::Out => {
                // Standing with no wish to go, or slowing past what the gear can be let in at, its foot stays down.
                let goes = drawn.torque.value() > 0.0 || centre * ratio > STALLS;
                if wanted != self.gear {
                    self.gear = wanted;
                    if let Some(b) = self.line.parts.get_mut(self.line.gears) {
                        b.select(Some(wanted), Newtons::new(HAND));
                    }
                }
                let gears = self.line.parts.get(self.line.gears);
                if goes && gears.is_some_and(|b| b.state() == Synchro::Engaged(self.gear)) {
                    self.change = Change::In(0.0);
                }
            }
            Change::In(share) => {
                // Let in as the engine takes it up, and eased out again where that would stall it.
                let feels = ((crank - IDLES) / FEELS).clamp(-1.0, 1.0);
                let feels = if centre * ratio > IDLES + FEELS { 1.0 } else { feels };
                self.change = if share >= 1.0 {
                    Change::None(0.0)
                } else if share <= 0.0 && feels < 0.0 {
                    Change::Out
                } else {
                    Change::In((share + feels * h / CLOSES).clamp(0.0, 1.0))
                };
                if let Some(c) = self.line.parts.get_mut(self.line.clutch) {
                    c.set_clamp(full(c) * share);
                }
            }
        }
        self.run.rack = if matches!(self.change, Change::None(_)) {
            let asked = drawn.engine.value() * drawn.ratio / ratio;
            (self.run.rack + TRIM * (asked - self.heard) * h).clamp(0.0, 1.0)
        } else {
            let least = if drawn.torque.value() > 0.0 { LAUNCHES } else { IDLES };
            (GOVERNS * ((centre * ratio).max(least) - crank)).clamp(0.0, 1.0)
        };
        // Its pump draws nothing from an empty tank, whatever the rack.
        if self.left().0.value() <= 0.0 {
            self.run.rack = 0.0;
        }
    }

    /// The torques on its shafts for the coming step: the engine's `(torque, damping)`, the alternator's and its gears' loss.
    fn turned(&mut self, kind: &Archetype, drawn: &Drawn, (torque, damping): (f64, f64)) {
        let ratio = kind.gears.get(self.gear).copied().unwrap_or(1.0);
        self.line.parts.apply(self.line.crank, drawn.alternator.value() - torque, damping);
        let through = if matches!(self.change, Change::None(_)) { self.heard - drawn.alternator.value() } else { 0.0 };
        self.line.parts.apply(self.line.centre, (1.0 - kind.efficiency) * through.max(0.0) * ratio, 0.0);
    }
}

/// The car's dry clutch: one organic disc, its facings 300 mm across.
fn dry_clutch(kind: &Archetype) -> ClutchSpec {
    ClutchSpec {
        faces: 2.0,
        outer: Meters::new(0.15),
        inner: Meters::new(0.10),
        friction: Stribeck::organic(0.35, 0.3),
        runaway: KilogramMetersSquared::new(SHAFT.0.min(kind.flywheel.value())),
    }
}

/// The car's synchromesh box, its final drive in its ratios: brass cones of 70 mm at 6.5°.
fn synchromesh(kind: &Archetype) -> SynchroSpec {
    SynchroSpec {
        gears: kind.gears.clone(),
        mu: 0.1,
        radius: Meters::new(0.035),
        angle: Radians::new(0.1134),
        index: RadiansPerSecond::new(2.0),
    }
}

impl Car {
    /// One step on `road` behind its own engine, giving what its driver asks (`drawn`). False where a tyre's row could
    /// not be set.
    pub fn driven(&mut self, road: &impl Road, power: &mut Power, kind: &Archetype, drawn: &Drawn) -> bool {
        let h = DT_COUPLED;
        let (angle, speed) = power.crank(&self.world);
        let centre = power.shaft(&self.world, power.line.centre).1;
        power.worked(kind, drawn, (speed, centre), h);
        let mut inputs = Inputs::warm(angle, speed, h, power.run.rack);
        inputs.t_coolant = power.coolant.value();
        let out = power.run.engine.step(&inputs);
        power.heard += (out.torque - out.damping * speed - power.heard) * h / HEARD;
        if let Some(air) = Kelvin::new(AIR) {
            power.coolant = kind.warmed(power.coolant, Watts::new(out.q_coolant), air, Seconds::new(h));
        }
        power.turned(kind, drawn, (out.torque, out.damping));
        // Its driver presses the brakes for what its engine, dragged round, does not hold back of itself.
        let ratio = kind.gears.get(power.gear).copied().unwrap_or(1.0);
        let dragged = if matches!(power.change, Change::None(_)) { power.heard.min(0.0) * ratio } else { 0.0 };
        self.brakes(0.25 * (drawn.torque.value() - dragged));
        power.link.before(&mut self.world, &mut power.line.parts);
        let fine = self.go(road);
        power.link.after(&self.world, &mut power.line.parts);
        fine
    }
}

/// A shaft of polar inertia `inertia` in the car's frame, its middle `at` in it, turning at `rate` rad/s about `+z`.
pub(crate) fn shaft(car: &mut Car, at: DVec3, inertia: f64, rate: f64) -> Option<(BodyId, JointId)> {
    let (frame, v, w) = car.motion();
    let place = frame.transform_point(at);
    let shape = Shape::Sphere { radius: Meters::new(0.05) };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(place, frame.rotation));
    desc.velocity = v + w.cross(place - frame.position);
    desc.angular_velocity = w + frame.rotation * DVec3::Z * rate;
    let across = KilogramMetersSquared::new(0.5 * inertia + 0.01);
    let mass = MassProperties {
        mass: Kilograms::new(SHAFT.1),
        inertia: [across, across, KilogramMetersSquared::new(inertia)],
        volume: shape.volume(),
    };
    let body = car.world.add_body(&desc.with_mass(mass)).ok()?;
    car.world.set_group(body, 1);
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, at, DVec3::ZERO, DVec3::Z);
    Some((body, car.world.add_joint(car.frame, body, &hinge).ok()?))
}

/// A hinge's angle and rate, rad and rad/s.
pub(crate) fn turning(world: &World, joint: JointId) -> (f64, f64) {
    match world.joint_motion(joint) {
        Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
        _ => (0.0, 0.0),
    }
}
