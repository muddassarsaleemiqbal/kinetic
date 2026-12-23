//! A trailed fixed chamber round baler behind a tractor (`docs/catalogue/farm.md`, Crop tools; `docs/decisions.md` §1059).
//!
//! - **In.** Its pick-up combs a swath of hay off the stubble, its rotor drags that through a channel under it, and its rollers turn what comes into a bale ([`kn_crop`]).
//! - **Its drive** is the tractor's 540 rpm PTO with its engine and a cam clutch ([`super::pto`]). The rotor and the bale hold it back by what they take, so a lump in the swath can block the
//!   channel, and the clutch cuts out. The driver drops the channel's floor and starts the PTO anew ([`Baler::clear`]).
//! - **The bale** is a body in the chamber that grows heavier on the baler's axle. Once it presses the tailgate as hard as that is set, the driver stops, the net goes round it, the gate swings up,
//!   and it drops out, springs out against its net and rolls as far as its foot lets it. On a hill it can roll away; without its net it falls apart.
//!
//! The tractor is a drive that keeps its speed. The masses are **estimates** of the class.

mod build;

use kn_couple_traction::{Road, RoadPoint, Tyre};
use kn_crop::{Bale, Chamber, Channel, Crop, Net, Pickup};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Drive, ExternalKind, ExternalRowId, JointId, JointMotion, RowSide, World};
use kn_units::{
    Kilograms, KilogramsPerSecond, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, Pascals,
    RadiansPerSecond, Seconds,
};

use super::pto::{BentReading, Limiter, PtoReading, PtoRig};
use crate::lod::car::dry;

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.81;
/// How fast it is driven, m/s (5.4 km/h), how fast the tractor comes up to that, m/s², and its pull, N.
const SPEED: f64 = 1.5;
const COMES: f64 = 0.8;
const PULLS: f64 = 4.0e4;
/// The swath: hay, kg a metre and m high: 10.8 t/h at that speed.
const SWATH: (f64, f64) = (2.0, 0.4);
/// What the tailgate's oil lets the chamber come to, Pa: 171 kg/m³ of hay.
const SET: f64 = 28.7e3;
/// The PTO's speed at work and the least that the driver feeds on at, rpm; and how many times slower the rotor turns.
const AT: f64 = 540.0;
const LEAST: f64 = 400.0;
const SLOWER: f64 = 4.5;
/// What pick-up and rotor take to lift and drag loose crop, J/kg: 0.4 kWh/t (`kn_crop`'s chamber test).
const FEEDS: f64 = 1440.0;
/// The gate's hydraulics: how fast it swings, rad/s, how far, and its cylinders' torque, N·m.
const SWINGS: (f64, f64, f64) = (0.6, 1.25, 2.0e4);
/// How long the driver waits for the bale to be out, s, and how far on the baler goes before its gate shuts, m.
const WAITS: f64 = 3.0;
const CLEARS: f64 = 3.0;
/// A lump in the swath, kg, and how long it takes to be swallowed, s.
const LUMP: (f64, f64) = (40.0, 0.4);
/// How the driver turns the tractor against the baler on the spot, rad, how fast at most, rad/s, and how straight it stands before driving on, rad.
const TURNED: [f64; 3] = [0.0, 0.4, 1.1];
const TURNS: f64 = 0.3;
const STRAIGHT: f64 = 0.01;
/// How far the channel's floor drops, m.
const DROPS: f64 = 0.25;

/// The ground: a plane that climbs ahead at this slope, rad.
#[derive(Clone, Copy, Debug)]
struct Hill(f64);

impl Hill {
    fn turn(self) -> DQuat {
        DQuat::from_rotation_z(self.0)
    }
}

impl Road for Hill {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        Some(dry(DVec3::new(at.x, at.x * libm::tan(self.0), at.z), self.turn() * DVec3::Y))
    }
}

/// What it is at.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Stage {
    /// Driving along its swath.
    #[default]
    Baling,
    /// Standing, its net going round the bale: how often it has.
    Wrapping(f64),
    /// Its gate going up.
    Opening,
    /// The bale out, for so long, s.
    Out(f64),
    /// Going on from where it was, m along its way, before the gate shuts.
    Clearing(f64),
    /// Its gate going down.
    Shutting,
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BalerReading {
    /// How far it has come along its way, m, and how fast it goes, m/s.
    pub along: (f64, f64),
    /// What it is at.
    pub stage: Stage,
    /// The bale in its chamber: kg, kg/m³, and what it presses the gate with, Pa.
    pub bale: (f64, f64, f64),
    /// The crop in the channel under its rotor, kg/m³.
    pub channel: f64,
    /// What it takes from the PTO over its own drag, W.
    pub power: f64,
    /// How fast it takes the crop up, kg/s, and what it has left on the field, kg.
    pub crop: (f64, f64),
    /// How many bales lie out, and how many fell apart.
    pub out: (usize, u32),
    /// The last one out: its kilograms, its radius, m, and how far behind the baler's hitch it lies.
    pub last: Option<(f64, f64, f64)>,
}

/// A bale on the field, with the row its foot holds it back by.
struct Lying {
    body: BodyId,
    foot: ExternalRowId,
    bale: Bale,
}

/// Its bodies, joints and rows.
struct Parts {
    tractor: BodyId,
    drives: ExternalRowId,
    /// What holds the tractor's heading.
    steers: ExternalRowId,
    tyres: [Tyre; 2],
    chassis: BodyId,
    /// The gate's body, and its hinge.
    door: BodyId,
    gate: JointId,
    /// The bale in its chamber, its hinge and the row its rollers turn it by, but while its gate is up.
    turning: Option<(BodyId, JointId, ExternalRowId)>,
}

/// What the baler's works are drawn from: its bodies, the places on them, m from their middles, and how far each part has gone.
#[derive(Clone, Copy, Debug)]
pub struct Works {
    /// The tractor, how high its middle stands, and its drawbar's pin.
    pub tractor: BodyId,
    /// Over the ground, m.
    pub stands: f64,
    /// From its middle.
    pub pin: DVec3,
    /// The baler without its gate.
    pub chassis: BodyId,
    /// The gate, whose middle lies `behind` the chamber's axis when it is shut.
    pub door: BodyId,
    /// The chamber's axis on the chassis.
    pub axis: DVec3,
    /// From the gate's middle to that axis.
    pub behind: DVec3,
    /// The pick-up's axle on the chassis.
    pub picks: DVec3,
    /// The gearbox's shaft there.
    pub gearbox: DVec3,
    /// The chamber's radius to its rollers' faces and its width.
    pub chamber: [f64; 2],
    /// How far the tractor has gone, m, and goes, m/s.
    pub along: f64,
    /// Its speed.
    pub goes: f64,
    /// How far the rollers' faces have gone, m, and go, m/s.
    pub rolled: f64,
    /// Their speed.
    pub rolls: f64,
    /// How many times as fast the pick-up's tines go.
    pub tines: f64,
    /// Whether the net is being wound on.
    pub nets: bool,
}

/// The baler behind its tractor.
pub struct Baler {
    /// The world.
    pub world: World,
    parts: Parts,
    hill: Hill,
    /// The tractor's PTO and engine, and what it drives.
    pto: PtoRig,
    pickup: Pickup,
    channel: Channel,
    chamber: Chamber,
    crop: Crop,
    /// What is in the chamber, kg, and what the bale's body was last given.
    mass: f64,
    given: f64,
    /// How often the net is to go round.
    layers: u32,
    stage: Stage,
    stops: bool,
    /// Which way of [`TURNED`] the driver has the tractor.
    turn: usize,
    /// Whether a new PTO shaft goes on, in place of a broken one, once it stands straight.
    refit: bool,
    lump: f64,
    left: f64,
    goes: f64,
    /// How far its rollers' faces have gone, m.
    rolled: f64,
    time: f64,
    /// The swath ahead of it, by how far along it lies.
    swath: Vec<(f64, BodyId)>,
    lying: Vec<Lying>,
    apart: u32,
    reading: BalerReading,
}

impl Baler {
    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> BalerReading {
        self.reading
    }

    /// The PTO that drives it, and the engine and clutch before that.
    #[must_use]
    pub const fn pto(&self) -> PtoReading {
        self.pto.reading()
    }

    /// Where its chamber is.
    #[must_use]
    pub fn at(&self) -> DVec3 {
        self.world.pose(self.parts.chassis).map_or(DVec3::ZERO, |p| p.position)
    }

    /// Its wheels, each with its tyre's radius and width, m.
    #[must_use]
    pub fn wheels(&self) -> Vec<(BodyId, [f64; 2])> {
        let size = |t: &Tyre| [t.size().free.value(), t.size().width.value()];
        self.parts.tyres.iter().map(|t| (t.wheel(), size(t))).collect()
    }

    /// How steeply its field climbs, rad.
    #[must_use]
    pub const fn slope(&self) -> f64 {
        self.hill.0
    }

    /// How often its net is to go round, and whether it has been stopped.
    #[must_use]
    pub const fn set(&self) -> (u32, bool) {
        (self.layers, self.stops)
    }

    /// Has the net go round `layers` times from now on; none leaves the bale bare.
    pub const fn wrap(&mut self, layers: u32) {
        self.layers = layers;
    }

    /// Stops the tractor, or drives on.
    pub const fn stop(&mut self) {
        self.stops = !self.stops;
    }

    /// Turns the tractor sharper against the baler, its PTO running on, or from the sharpest back straight, with a new PTO shaft if the last one broke; how far it now turns it, rad.
    pub fn turn(&mut self) -> f64 {
        self.turn = (self.turn + 1) % TURNED.len();
        self.refit = self.turn == 0;
        self.wants()
    }

    fn wants(&self) -> f64 {
        TURNED.get(self.turn).copied().unwrap_or(0.0)
    }

    /// The PTO shaft between tractor and baler.
    #[must_use]
    pub fn shaft(&self) -> Option<BentReading> {
        self.pto.bent(&self.world)
    }

    /// Has it work on for `hours` as it now does, the boots of its PTO shaft's joints torn.
    pub fn toil(&mut self, hours: f64) {
        self.pto.toil(hours);
    }

    /// How far the tractor is turned against its way, rad.
    #[must_use]
    pub fn heading(&self) -> f64 {
        let x = self.world.pose(self.parts.tractor).map_or(DVec3::X, |p| p.rotation * DVec3::X);
        libm::asin(-(self.hill.turn().inverse() * x).z.clamp(-1.0, 1.0))
    }

    /// Sets how high its pick-up's tines run.
    pub const fn lift(&mut self, height: Meters) {
        self.pickup.height = height;
    }

    /// Has it meet a lump of 40 kg in the swath.
    pub const fn lump(&mut self) {
        self.lump = LUMP.0;
    }

    /// Drops the floor of its channel and stops the PTO, or, with it stopped, starts it again; the floor comes up once the channel is clear.
    pub fn clear(&mut self) {
        self.refit = true;
        if self.pto.reading().engaged {
            self.channel.dropped = Meters::new(DROPS);
        }
        self.pto.toggle();
    }

    fn turned(&self, joint: JointId) -> f64 {
        match self.world.joint_motion(joint) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => 0.0,
        }
    }

    /// How far the tractor is along its way, m.
    fn along(&self) -> f64 {
        let ahead = self.hill.turn() * DVec3::X;
        self.world.pose(self.parts.tractor).map_or(0.0, |p| p.position.dot(ahead))
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let rpm = self.pto.reading().rotor_rpm;
        let on = match self.stage {
            Stage::Baling => rpm > LEAST && !self.stops && self.turn == 0 && self.heading().abs() < STRAIGHT,
            Stage::Clearing(_) => true,
            _ => false,
        };
        let to = if on { SPEED } else { 0.0 };
        self.goes += (to - self.goes).clamp(-2.0 * COMES * DT, COMES * DT);
        let drive = ExternalKind::Bounded { cap: PULLS, slope: 0.0, rate: self.goes };
        let _ = self.world.set_external_row(self.parts.drives, drive);
        let rate = (2.0 * (self.wants() - self.heading())).clamp(-TURNS, TURNS);
        let rate = if self.goes > 0.0 { 0.0 } else { rate };
        let _ = self.world.set_external_row(self.parts.steers, ExternalKind::Bounded { cap: 1.0e8, slope: 0.0, rate });
        if self.refit && self.heading().abs() < STRAIGHT {
            self.refit = false;
            if self.shaft().is_some_and(|s| s.state != kn_couple_machines::PtoState::Whole) {
                let _ = self.pto.renew();
            }
        }
        let (flow, power) = self.presses(rpm);
        self.stage = self.goes_on(rpm);
        let open = matches!(self.stage, Stage::Opening | Stage::Out(_) | Stage::Clearing(_));
        let (rate, far, torque) = SWINGS;
        let to = if open { far } else { 0.0 };
        let miss = ((to - self.turned(self.parts.gate)) * 4.0).clamp(-rate, rate);
        let damping = torque / rate;
        let drive = Drive::Torque {
            torque: NewtonMeters::new(damping * miss),
            damping: NewtonMeterSecondsPerRadian::new(damping),
        };
        self.world.set_joint_drive(self.parts.gate, drive);
        self.rolls();
        for t in &mut self.parts.tyres {
            t.prepare(&mut self.world, &self.hill);
        }
        self.world.step();
        for t in &mut self.parts.tyres {
            t.finish(&self.world);
        }
        self.time += DT;
        self.read(flow, power);
    }

    /// The crop's way through it over a step, and what it holds the PTO back with: how much comes, kg/s, and the power, W.
    fn presses(&mut self, rpm: f64) -> (f64, f64) {
        let share = rpm.max(0.0) / AT;
        let along = self.along() - build::PICKS;
        let share_up = if self.stage == Stage::Baling && share > 0.1 {
            self.pickup.lifts(Meters::new(SWATH.1), MetersPerSecond::new(self.goes))
        } else {
            0.0
        };
        let passes = SWATH.0 * self.goes;
        self.left += passes * (1.0 - share_up) * DT;
        let lumps = if passes * share_up > 0.0 { (self.lump / DT).min(LUMP.0 / LUMP.1) } else { 0.0 };
        self.lump -= lumps * DT;
        let flow = passes * share_up;
        while let Some(&(at, body)) = self.swath.first().filter(|(at, _)| *at < along) {
            // What it does not lift stays lying.
            if share_up > 0.5 {
                self.world.remove_body(body);
            }
            self.swath.remove(0);
            let end = self.swath.last().map_or(at, |s| s.0) + build::PIECE;
            self.swath.extend(build::swath(&mut self.world, self.hill, end).map(|b| (end, b)));
        }
        let omega = rpm.max(0.0) * core::f64::consts::PI / 30.0;
        let rotor = RadiansPerSecond::new(omega / SLOWER);
        let goes = self.channel.step(KilogramsPerSecond::new(flow + lumps), rotor, Seconds::new(DT)).value();
        self.mass += goes;
        if self.channel.dropped.value() > 0.0 && self.channel.holds.value() < 1.0 && share > 0.5 {
            self.channel.dropped = Meters::new(0.0);
        }
        // Each by the power it takes at the speed it is turned.
        let drags = self.channel.drags(&self.crop).value() / SLOWER;
        let rim = self.chamber.drag(&self.crop, Kilograms::new(self.mass)).value() * self.chamber.speed.value();
        let at = AT * core::f64::consts::PI / 30.0;
        let torque = drags + (FEEDS * flow + rim) / at;
        self.pto.load(torque);
        self.pto.step_in(&mut self.world);
        self.turns(share);
        (flow, torque * omega)
    }

    /// The bale in the chamber turned by its rollers at `share` of their speed, and as heavy as what has come into it.
    fn turns(&mut self, share: f64) {
        let Some((body, _, row)) = self.parts.turning else { return };
        if self.mass > self.given + 2.0 {
            self.given = self.mass;
            let r = build::fills(&self.chamber, &self.crop, self.mass);
            let made = build::bale(self.mass, r, self.chamber.width.value());
            let _ = made.is_some_and(|made| self.world.reshape(body, &made));
        }
        self.rolled += share * self.chamber.speed.value() * DT;
        let rate = share * self.chamber.speed.value() / self.chamber.radius.value();
        let _ = self.world.set_external_row(row, ExternalKind::Bounded { cap: 5.0e3, slope: 0.0, rate });
    }

    /// Where its work stands after a step.
    fn goes_on(&mut self, rpm: f64) -> Stage {
        match self.stage {
            Stage::Baling => {
                let full = self.chamber.pressure(&self.crop, Kilograms::new(self.mass)).value() >= SET;
                if full { Stage::Wrapping(0.0) } else { Stage::Baling }
            }
            Stage::Wrapping(turns) => {
                let round = core::f64::consts::TAU * self.chamber.radius.value();
                let turns = turns + rpm.max(0.0) / AT * self.chamber.speed.value() / round * DT;
                if self.goes > 0.0 || turns < f64::from(self.layers) { Stage::Wrapping(turns) } else { Stage::Opening }
            }
            Stage::Opening if self.turned(self.parts.gate) > 0.9 * SWINGS.1 => {
                self.lets_out();
                Stage::Out(0.0)
            }
            Stage::Out(t) if t > WAITS => Stage::Clearing(self.along()),
            Stage::Out(t) => Stage::Out(t + DT),
            Stage::Clearing(from) if self.along() - from > CLEARS => Stage::Shutting,
            Stage::Shutting if self.turned(self.parts.gate) < 0.05 => {
                self.parts.turning = build::turning(&mut self.world, self.parts.chassis);
                Stage::Baling
            }
            stage => stage,
        }
    }

    /// Lets the bale out of its chamber.
    fn lets_out(&mut self) {
        let Some((body, hinge, _)) = self.parts.turning.take() else { return };
        let wrap = (&Net::KNITTED, f64::from(self.layers));
        let _ = self.world.break_joint_now(hinge);
        if let Some(bale) = Bale::out(&self.chamber, &self.crop, Kilograms::new(self.mass), wrap) {
            let made = build::bale(self.mass, bale.radius.value(), bale.width.value());
            let _ = made.is_some_and(|made| self.world.reshape(body, &made));
            self.world.set_group(body, 0);
            let side = RowSide::Body { body, force: DVec3::ZERO, point: DVec3::ZERO, moment: DVec3::Z };
            let free = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
            if let Ok(foot) = self.world.add_external_row(&[side], free) {
                self.lying.push(Lying { body, foot, bale });
            }
        } else {
            let at = self.world.pose(body).map(|p| p.position);
            self.world.remove_body(body);
            self.apart += 1;
            if let Some(at) = at {
                let _ = build::heap(&mut self.world, self.hill, at);
            }
        }
        (self.mass, self.given) = (0.0, 0.0);
    }

    /// The bales on the field over the coming step: what holds each back is its foot's, about its own axis, where it stands on the ground.
    fn rolls(&mut self) {
        let up = self.hill.turn() * DVec3::Y;
        for l in &self.lying {
            let Some(pose) = self.world.pose(l.body) else { continue };
            let axis = pose.rotation * DVec3::X;
            let r = l.bale.radius.value();
            let down = pose.position.dot(up) < r + 0.05;
            let cap = if down { l.bale.rolling(G) * l.bale.mass.value() * G * r } else { 0.0 };
            let side = RowSide::Body { body: l.body, force: DVec3::ZERO, point: pose.position, moment: axis };
            let _ = self.world.set_external_row_sides(l.foot, &[side])
                && self.world.set_external_row(l.foot, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 });
        }
    }

    fn read(&mut self, flow: f64, power: f64) {
        let ahead = self.hill.turn() * DVec3::X;
        let speed = self.world.velocity(self.parts.tractor).map_or(0.0, |(v, _)| v.dot(ahead));
        let mass = Kilograms::new(self.mass);
        let pressure: Pascals = self.chamber.pressure(&self.crop, mass);
        let along = self.along();
        let last = self.lying.last().and_then(|l| {
            let at = self.world.pose(l.body)?.position.dot(ahead);
            Some((l.bale.mass.value(), l.bale.radius.value(), along - build::HITCH - at))
        });
        self.reading = BalerReading {
            along: (along, speed),
            stage: self.stage,
            bale: (self.mass, self.chamber.density(mass).value(), pressure.value()),
            channel: self.channel.density().value(),
            power,
            crop: (flow, self.left),
            out: (self.lying.len(), self.apart),
            last,
        };
    }
}

#[cfg(test)]
mod tests;
