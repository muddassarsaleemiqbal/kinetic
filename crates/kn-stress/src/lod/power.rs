//! The car's engine and driveline near by (`docs/design/lod-systems.md` §2.1, LOD-13): MECH-05's 4.5 L diesel, cylinder
//! by cylinder, on a crank in the frame, one gear of its box to a centre differential and one on each axle, and its
//! coolant warmed by the engine's own heat. Far away its engine's map stands in for all of it
//! ([`kn_lod_systems::StatWorld::drive`]), and it is fitted again, running, as the car comes near.

use kn_couple_lod::engine_at;
use kn_couple_machines::DrivelineLink;
use kn_couple_traction::Road;
use kn_drivetrain::differential::{Bias, Differential};
use kn_drivetrain::{Driveline, Shaft};
use kn_engine::engine::{Engine, Inputs};
use kn_lod_systems::{Archetype, Drawn, StatAgent};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{Kelvin, KilogramMetersSquared, Kilograms, Meters, RadiansPerSecond, Seconds, Watts};

use super::Car;
use crate::DT_COUPLED;
use crate::machines::specs::four_five;

#[cfg(test)]
mod tests;

/// How long the torque its driver hears is a mean over, s: a few of its cycles.
const HEARD: f64 = 0.1;
/// How fast its driver turns the rack by what the torque misses, a share of its whole a second for each N·m.
const TRIM: f64 = 0.004;
/// How long the engine is run up before it is fitted, s.
const RUN_UP: f64 = 6.0;
/// A shaft's inertia about its axis past the crank, kg·m², and any shaft's mass, kg.
const SHAFT: (f64, f64) = (0.05, 1.0);
/// Air's temperature, K.
const AIR: f64 = 288.15;

/// The car's engine, driveline and coolant.
pub struct Power {
    line: Driveline,
    link: DrivelineLink,
    joints: Vec<JointId>,
    bodies: Vec<BodyId>,
    crank: Shaft,
    engine: Engine,
    /// Its crank's angle where its hinge reads none, rad.
    angle: f64,
    rack: f64,
    /// The mean torque it gives, N·m.
    heard: f64,
    /// Its coolant's temperature.
    coolant: Kelvin,
    /// The fuel left in the tank as it was fitted, and what it had burnt by then, kg.
    fuel: (f64, f64),
}

impl Power {
    /// Fits the engine and its driveline to `car`, in the gear and at the load its driver has asked (`drawn`), run up
    /// beforehand to its wheels' speed. `None` if a part cannot be built or the engine cannot give that.
    #[must_use]
    pub fn fit(car: &mut Car, kind: &Archetype, (agent, drawn): (&StatAgent, &Drawn)) -> Option<Self> {
        let hubs: Vec<JointId> = car.vehicle.wheels.iter().map(|w| w.hub).collect();
        // The hinges turn about +z: a car rolling along +x turns them backward.
        let wheel = -hubs.iter().map(|&h| turning(&car.world, h).1).sum::<f64>() / 4.0;
        let speed = wheel * drawn.ratio;
        let run = engine_at(&four_five(None)?, RadiansPerSecond::new(speed), drawn.engine, Seconds::new(RUN_UP))?;
        let mut line = Driveline::new();
        let (mut joints, mut bodies) = (Vec::new(), Vec::new());
        for (k, (inertia, rate)) in
            [(kind.flywheel.value(), speed), (SHAFT.0, wheel), (SHAFT.0, wheel), (SHAFT.0, wheel)]
                .into_iter()
                .enumerate()
        {
            let at = DVec3::X * (0.3 * f64::from(u32::try_from(k).ok()?) - 0.45);
            let (body, joint) = shaft(car, at, inertia, -rate)?;
            bodies.push(body);
            joints.push(joint);
        }
        joints.extend(&hubs);
        let [crank, centre, front, rear, fl, fr, rl, rr] = core::array::from_fn(|_| line.shaft());
        line.couple(&[(crank, 1.0), (centre, -drawn.ratio)]);
        for (carrier, sides) in [(centre, (front, rear)), (front, (fl, fr)), (rear, (rl, rr))] {
            let d = Differential::new(&mut line, carrier, sides, Bias::Open);
            line.add(d);
        }
        let link = DrivelineLink::new(&mut car.world, &mut line, &joints).ok()?;
        let fuel = (agent.fuel.value(), run.engine.books.fuel);
        let (heard, coolant) = (drawn.engine.value(), agent.engine);
        let (engine, angle, rack) = (run.engine, run.angle, run.rack);
        Some(Self { line, link, joints, bodies, crank, engine, angle, rack, heard, coolant, fuel })
    }

    /// Its crank's speed, rad/s, and the mean torque it gives, N·m.
    #[must_use]
    pub fn running(&self, car: &Car) -> (f64, f64) {
        (self.crank(&car.world).1, self.heard)
    }

    /// The fuel left and its coolant's temperature, for the car's books ([`kn_lod_systems::StatWorld::keep`]).
    #[must_use]
    pub fn left(&self) -> (Kilograms, Kelvin) {
        (Kilograms::new(self.fuel.0 - (self.engine.books.fuel - self.fuel.1)), self.coolant)
    }

    /// Takes it all out of `car`, whose map drives it from now on.
    pub fn take_out(self, car: &mut Car) {
        for &row in self.link.rows() {
            car.world.remove_external_row(row);
        }
        for body in self.bodies {
            car.world.remove_body(body);
        }
    }

    /// The crank's angle and speed, the way the engine turns it.
    fn crank(&self, world: &World) -> (f64, f64) {
        let (angle, rate) = self.joints.get(self.crank.index()).map_or((0.0, 0.0), |&j| turning(world, j));
        (self.angle - angle, -rate)
    }
}

impl Car {
    /// One step on `road` behind its own engine, giving what its driver asks (`drawn`). False where a tyre's row could
    /// not be set.
    pub fn driven(&mut self, road: &impl Road, power: &mut Power, kind: &Archetype, drawn: &Drawn) -> bool {
        let h = DT_COUPLED;
        let (angle, speed) = power.crank(&self.world);
        let mut inputs = Inputs::warm(angle, speed, h, power.rack);
        inputs.t_coolant = power.coolant.value();
        let out = power.engine.step(&inputs);
        power.heard += (out.torque - out.damping * speed - power.heard) * h / HEARD;
        power.rack = (power.rack + TRIM * (drawn.engine.value() - power.heard) * h).clamp(0.0, 1.0);
        if let Some(air) = Kelvin::new(AIR) {
            power.coolant = kind.warmed(power.coolant, Watts::new(out.q_coolant), air, Seconds::new(h));
        }
        power.line.apply(power.crank, -out.torque, out.damping);
        power.link.before(&mut self.world, &mut power.line);
        let fine = self.go(road);
        power.link.after(&self.world, &mut power.line);
        fine
    }
}

/// A shaft of polar inertia `inertia` in the car's frame, its middle `at` in it, turning at `rate` rad/s about `+z`.
fn shaft(car: &mut Car, at: DVec3, inertia: f64, rate: f64) -> Option<(BodyId, JointId)> {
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
fn turning(world: &World, joint: JointId) -> (f64, f64) {
    match world.joint_motion(joint) {
        Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
        _ => (0.0, 0.0),
    }
}
