//! T6's dump truck as a real machine (plan 1.19): a 12 t 4×4 carrying 10 t, its body on four sprung arms
//! (`crate::traction::rolling`) and 445/95R25 tyres, its 10.4 L engine driving all four through a converter, the
//! powershift box and two differentials (`powertrain`). It is loaded facing west and backs to its tip, so its driver
//! goes the way its mark lies: he puts the box in reverse or ahead once it all but stands, holds his speed by the
//! governor's lever, slows and holds it by the brakes, and steers it along its lane either way.

use kn_math::DVec3;
use kn_net::fluid::DIESEL;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};
use kn_storage::tank::{Shape, TankSpec};
use kn_terrain::Commit;
use kn_terrain_world::{GRAVITY, World as Ground};

use super::powertrain::{Gears, Motor, Powertrain, loaded, saved};
use crate::Hasher;
use crate::save::part;
use crate::terrain::hauler::{ACCEL, BODY, Haul, LOWER, MASS, NEAR, STILL, toward};
use crate::traction::rolling::{Make, Rolling, standing};

#[cfg(test)]
mod tests;

/// Its running gear: wheels of 250 kg with their tyres on arms of 60 kg and 0.6 m, front hubs and knuckles of 120 kg; the
/// tyres at 4.5 bar, let down from the road's for soft ground; springs that carry the loaded truck at 1.5 Hz.
const MAKE: Make = Make {
    mass: MASS,
    axles: [-2.0, 2.0],
    track: 1.0,
    body: BODY,
    pivot: -0.35,
    size: "445/95R25 174F",
    pressure: Some(4.5e5),
    wheel: 250.0,
    arm: 60.0,
    knuckle: 120.0,
    length: 0.6,
    ride: 1.5,
    damping: 0.35,
    sprung: MASS + 10_000.0 - 4.0 * (250.0 + 60.0) - 2.0 * 120.0,
    steer: 3.0e4,
};
/// Its box's group and range, and its axles' and hubs' gears: 1,650 rpm at 5 m/s.
const GEAR: (usize, usize) = (2, 0);
const FINAL: f64 = 4.1;
/// How fast its brakes take up what it runs over the speed asked, 1/s, past this much over, m/s; their most, m/s²; and
/// their hold while it stands.
const TAKE_UP: f64 = 4.0;
const OVER: f64 = 0.1;
const BRAKES: f64 = 4.0;
const HELD: f64 = 0.5 * GRAVITY;
/// How slow it must go before its driver changes direction, m/s.
const TURNS: f64 = 0.2;
/// Its tank under its bed's side, 1.4 m long, with one baffle and its pick-up in the middle of its floor; and its fuel, L.
const TANK: TankSpec = TankSpec {
    shape: Shape::Box,
    size: DVec3::new(1.4, 0.55, 0.6),
    density: DIESEL.density.value(),
    baffles: 1,
    walls: 0,
    pickup: DVec3::new(0.05, -0.25, 0.0),
};
const FUEL: f64 = 230.0;
/// The length over which its driver takes up a miss across the lane, m, and the steering's lock, rad.
const LOOK: f64 = 4.0;
const LOCK: f64 = 0.6;

/// A dump truck.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Dumper {
    /// Its lane's middle, z, m.
    line: f64,
    rig: Rolling,
    /// The crane that holds it by its mass centre while it is let down.
    crane: ExternalRowId,
    #[serde(skip)]
    power: Option<Powertrain>,
    /// The speed its driver asks along the lane, m/s, positive the way it faces; the time since it set off, s.
    asked: f64,
    time: f64,
}

impl Dumper {
    /// A truck numbered `id` standing at (`x`, `z`) facing west on level ground at height nought. `None` for a part the
    /// world refuses.
    #[must_use]
    pub fn new(world: &mut World, (x, z): (f64, f64), id: u32) -> Option<Self> {
        let pose = standing((x, z), MAKE.height()?, core::f64::consts::PI);
        let rig = Rolling::new(world, id, &MAKE, (pose, 0.0))?;
        let lift = [RowSide::Body { body: rig.body, force: DVec3::Y, point: pose.position, moment: DVec3::ZERO }];
        let crane = world.add_external_row(&lift, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()?;
        let r = rig.wheels.first()?.radius;
        let gears = Gears { motor: Motor::Six, gear: GEAR, finals: [FINAL; 2], radii: [r; 2], locked: true };
        let power = Powertrain::new(world, (rig.body, id), rig.hubs()?, gears, 0.0)?.plumbed(TANK, FUEL)?;
        Some(Self { line: z, rig, crane, power: Some(power), asked: 0.0, time: 0.0 })
    }

    /// The front axle's angle that keeps it on its lane going at `v`, positive the way it faces: with its rear axle's
    /// miss `e` across the lane and its heading's miss `ψ`, the turn `κ = −e / l² − 2 sgn(v) ψ / l` takes both out as a
    /// critically damped second-order lag over the length `l`, ahead and in reverse alike (`e′ = ψ`, `ψ′ = sgn(v) κ` per
    /// metre gone, a bicycle's kinematics: R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., 2012, §2.2).
    fn turn(&self, axle: DVec3, facing: f64, v: f64) -> f64 {
        let e = axle.z - self.line;
        let psi = libm::remainder(facing - core::f64::consts::PI, core::f64::consts::TAU);
        let way = if v < 0.0 { -1.0 } else { 1.0 };
        let turn = -e / (LOOK * LOOK) - 2.0 * way * psi / LOOK;
        libm::atan(MAKE.base() * turn).clamp(-LOCK, LOCK)
    }
}

impl Haul for Dumper {
    fn body(&self) -> BodyId {
        self.rig.body
    }

    fn drive(&mut self, world: &mut World, mark: f64, load: f64) -> bool {
        let Some(pose) = world.pose(self.rig.body) else { return false };
        let Some((v, _)) = world.velocity(self.rig.body) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        let ease = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (self.time / LOWER).min(1.0));
        let point = pose.transform_point(self.rig.balance);
        let lift = [RowSide::Body { body: self.rig.body, force: DVec3::Y, point, moment: DVec3::ZERO }];
        let cap = (MASS + load) * GRAVITY * (1.0 - ease);
        let _ = world.set_external_row_sides(self.crane, &lift)
            && world.set_external_row(self.crane, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 });
        let ahead = pose.rotation * DVec3::X;
        let going = v.dot(ahead);
        let miss = mark - pose.position.x;
        let there = miss.abs() < NEAR && going.abs() < STILL && ease >= 1.0;
        // It moves off once it stands on its tyres, and stays where it stopped until its mark moves.
        let hold = there || ease < 1.0;
        let want = if hold { 0.0 } else { toward(miss) * ahead.x.signum() };
        // He gathers speed gently, and slows as his mark comes near, from the top of the speed he could stop from.
        let slowing = want * self.asked > 0.0 && want.abs() < self.asked.abs();
        self.asked = if slowing { want } else { want.clamp(self.asked - ACCEL * h, self.asked + ACCEL * h) };
        let axle = pose.transform_point(DVec3::X * MAKE.axles[0]);
        let angle = self.turn(axle, libm::atan2(-ahead.z, ahead.x), self.asked);
        let _ = self.rig.steer(world, &MAKE, angle);
        let Some(power) = &mut self.power else { return false };
        let back = self.asked < 0.0;
        let changing = !hold && back != power.reversing();
        if changing && going.abs() < TURNS {
            power.reverse(back);
        }
        let along = if power.reversing() { -going } else { going };
        let speed = self.asked.abs();
        let brakes = if hold || changing {
            HELD
        } else {
            let (sure, over) = if slowing { (ACCEL, 0.0) } else { (0.0, OVER) };
            (sure + (along - speed - over) * TAKE_UP).clamp(0.0, BRAKES)
        };
        self.rig.brake(MASS + load, brakes);
        power.before(world, (!hold && !changing).then_some(speed), along, h);
        there
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        self.rig.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        if let Some(p) = &mut self.power {
            p.after(world);
        }
        self.rig.commits(world, ground, out);
    }

    fn describe(&self) -> String {
        let way = if self.power.as_ref().is_some_and(Powertrain::reversing) { "backing" } else { "ahead" };
        format!("going {way} at {:.0} km/h", 3.6 * self.asked.abs())
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self, saved(self.power.as_ref())?), "a dump truck")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (kept, power): (Self, Option<Vec<u8>>) = part::read(bytes, "a dump truck")?;
        *self = Self { power: loaded(self.power.take(), power)?, ..kept };
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.asked);
        h.f64(self.time);
    }
}
