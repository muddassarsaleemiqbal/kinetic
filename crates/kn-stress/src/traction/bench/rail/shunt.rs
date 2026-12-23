//! The shunter that drives itself (`rail.md` §6.1, §6.2, §7): a battery locomotive of 80 t with a loaded wagon behind it,
//! a motor geared to each of its axles, standing on fallen leaves. It draws away with its creep control or with
//! none, runs through a turnout whose blades a machine throws, and into a buffer stop: on the straight track one clamped
//! to the rails, which slides along them, on the siding one built into the ground. It can back off and come again.

mod power;

use kn_align::Piece;
use kn_couple_traction::{BufferStop, Buffered, Buffers, Hitch};
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::coupler::{Draft, Screw};
use kn_rail::creep::Railhead;
use kn_rail_network::{EdgeEnd, EdgeId, End, Leg, Network, SwitchState};
use kn_units::{Meters, NewtonMeters, Newtons, NewtonsPerMeter, RadiansPerMeter};

use self::power::{Drive, Points, rims};
use super::stock::{Stock, level};
use crate::traction::train::profile::{FLANGEWAY, RADIUS, table};
use crate::traction::train::vehicle::{Design, Laid, WAGON, add};

/// The straight before the turnout's toe, its diverging curve, that curve's radius and the straight after it, m.
const APPROACH: f64 = 100.0;
const CURVE: f64 = 30.0;
const BEND: f64 = 190.0;
const AFTER: f64 = 60.0;
/// The locomotive's middle at the start, m, and where the leaves lie, m: under it.
const START: f64 = 40.0;
const LEAVES: [f64; 2] = [30.0, 60.0];
/// How far before its track's end a stop's face stands, m.
const FACE: f64 = 20.0;
/// What the sliding stop's shoes hold with, N, and how far they may slide, m: a stop of four pairs of 50 kN shoes.
const SHOES: (f64, f64) = (200e3, 14.0);
/// A category A buffer (EN 15551): 105 mm to 1 MN from nothing, giving back 35 %, its plunger a tube of 100 cm² steel 2 m
/// long, its head this far before the locomotive's middle, over the rails and aside, m.
const SPRING: Draft =
    Draft { preload: Newtons::new(0.0), solid: Newtons::new(1.0e6), stroke: Meters::new(0.105), returned: 0.35 };
const PLUNGER: f64 = 210.0e9 * 0.01 / 2.0;
const HEAD: [f64; 3] = [7.5, 1.05, 0.875];
/// The screw coupling: its hooks a metre apart, screwed up to 10 mm of slack, its drawgear's 3 MN/m (`rail.md` §5.1: 2.5 to 4) and an
/// 850 kN proof load, and its buffers' dry heads' friction.
const HOOK: f64 = 7.0;
const SCREW: Screw =
    Screw { slack: Meters::new(0.010), stiffness: NewtonsPerMeter::new(3.0e6), proof: Newtons::new(850e3) };
const DRY: f64 = 0.35;
/// The speeds the driver may ask for, m/s, down the track and up it, and a step of them.
const ASKS: [f64; 2] = [-3.0, 7.0];
const STEP: f64 = 1.0;
/// How hard the brakes slow it, m/s².
const SLOWS: f64 = 0.8;
/// How long it stands with nothing asked of it, or lies derailed, before it is set back, s, and what counts as standing, m/s.
const RESTS: f64 = 6.0;
const HALT: f64 = 0.02;

/// A four-axle battery shunter of 80 t, its frames riding on their axles.
pub const SHUNTER: Design =
    Design { body: 80_000.0 - 2.0 * 2_000.0 - 4.0 * 1_300.0, size: [14.0, 2.2, 2.8], deck: 2.4, ..WAGON };

/// What the shunter shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// Its speed up the track and the speed asked for, m/s.
    pub speed: f64,
    /// The speed its driver asks for, m/s.
    pub asked: f64,
    /// The largest current any of its motors carries, A.
    pub amps: f64,
    /// How much faster than it goes its fastest wheel's rim runs, m/s.
    pub slip: f64,
    /// Whether its creep control is heeded, and whether its brakes are on.
    pub controlled: bool,
    /// Whether its brakes are on.
    pub braked: bool,
    /// The route the point machine proves its blades locked for, reverse where true; none while they lie between.
    pub proved: Option<bool>,
    /// How far the blades' bar has come over, a share of its travel, and what the machine's motor draws, A.
    pub bar: f64,
    /// What the point machine's motor draws, A.
    pub draws: f64,
    /// What the stop before it pushes back with, N, and how far it has been pushed along, m.
    pub pushed: f64,
    /// How far the sliding stop has been pushed along, m.
    pub slid: f64,
    /// How many wheelsets have derailed.
    pub derailed: usize,
}

/// A motor on its axle, to draw.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geared {
    /// The wheelset it turns.
    pub axle: BodyId,
    /// How far its shaft has turned about the axle's own way, rad, and how fast it turns, rad/s.
    pub turned: f64,
    /// How fast it turns, rad/s.
    pub rate: f64,
    /// Its turns for each of the axle's.
    pub ratio: f64,
}

/// The shunter, its wagon, its points and its stops.
pub struct Shunt {
    stock: Stock,
    drive: Drive,
    points: Points,
    /// The stops at the straight track's end and the siding's.
    stops: [BufferStop; 2],
    routes: [EdgeId; 2],
    /// Where each stop's face stood as it was built, and the way its track runs out.
    faces: [(DVec3, DVec3); 2],
    asked: f64,
    braked: bool,
    /// Whether it has run into a stop and not come to a stand yet.
    struck: bool,
    /// Whether the blades are ordered to the siding.
    aside: bool,
    /// How long it has rested, s.
    rested: f64,
}

/// The wagon's hook on the shunter's, between their two pairs of buffers: each body and how high it stands over the rails.
fn screw(world: &mut World, [behind, ahead]: [(BodyId, f64); 2]) -> Option<Buffered> {
    let [out, high, side] = HEAD;
    let at = |(body, deck): (BodyId, f64), x: f64, z: f64| Hitch { body, point: DVec3::new(x, high - deck, z) };
    let heads = [side, -side].map(|z| [at(behind, out, z), at(ahead, -out, z)]);
    let buffers = Buffers { heads, spring: SPRING, plunger: NewtonsPerMeter::new(PLUNGER), friction: DRY };
    Buffered::new(world, [at(behind, HOOK, 0.0), at(ahead, -HOOK, 0.0)], SCREW, &buffers).ok()
}

/// The buffer stop `FACE` before the end of `edge`, before the body `loco`.
fn stop(
    (world, network): (&mut World, &Network),
    (edge, loco): (EdgeId, BodyId),
    (grip, run): (f64, f64),
) -> Option<(BufferStop, (DVec3, DVec3))> {
    let e = network.edge(edge)?;
    let f = e.frame(Meters::new(e.length().value() - FACE));
    let [ahead, high, side] = HEAD;
    let face = (DVec3::from(f.position.map(Meters::value)) + DVec3::from(f.up) * high, DVec3::from(f.tangent));
    let heads = [side, -side].map(|z| Hitch { body: loco, point: DVec3::new(ahead, high - SHUNTER.deck, z) });
    let shoes = (Newtons::new(grip), Meters::new(run));
    let stop = BufferStop::new(world, heads, (SPRING, NewtonsPerMeter::new(PLUNGER)), face, shoes).ok()?;
    Some((stop, face))
}

impl Shunt {
    /// The shunter standing on the leaves, asked for 4 m/s, the blades set straight on. `None` if it cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        Self::with(SHUNTER)
    }

    /// The same with a shunter of `design`.
    pub(super) fn with(design: Design) -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        let line = |length: f64| Piece::Line { length: Meters::new(length) };
        let arc = Piece::Arc { length: Meters::new(CURVE), curvature: RadiansPerMeter::new(1.0 / BEND) };
        let approach = level(&mut network, (0.0, 0.0, 0.0), &[line(APPROACH)])?;
        let main = level(&mut network, (APPROACH, 0.0, 0.0), &[line(CURVE + AFTER)])?;
        let siding = level(&mut network, (APPROACH, 0.0, 0.0), &[arc, line(AFTER)])?;
        let at = |edge, end| EdgeEnd { edge, end };
        network.buffer(at(approach, End::Start));
        let switch = network.turnout(at(approach, End::Finish), at(main, End::Start), at(siding, End::Start));
        if !network.frog(switch, Meters::new(FLANGEWAY)) {
            return None;
        }
        network.buffer(at(main, End::Finish));
        network.buffer(at(siding, End::Finish));
        network.throw(switch, SwitchState::Normal);
        let mut world = World::new(Settings::default());
        let lift = table.at(Meters::new(0.0)).lift.value();
        let designs = [design, WAGON];
        let mut vehicles = Vec::new();
        for (d, mid) in designs.iter().zip([START, START - SHUNTER.length]) {
            let laid = Laid { network: &network, edge: approach, mid, speed: 0.0, lift };
            vehicles.push(add(&mut world, d, &laid)?);
        }
        let [loco, wagon] = vehicles.as_slice() else { return None };
        let hooked = screw(&mut world, [(wagon.body, WAGON.deck), (loco.body, design.deck)])?;
        let (body, drive) = (loco.body, Drive::new(&mut world, loco)?);
        let (sliding, straight) = stop((&mut world, &network), (main, body), SHOES)?;
        let (fast, bent) = stop((&mut world, &network), (siding, body), (0.0, 0.0))?;
        let mut stock = Stock::new(world, network, table, vehicles);
        stock.screws = vec![hooked];
        stock.network.keep_heads(approach);
        if let Some(heads) = stock.network.heads_mut(approach) {
            heads.lay(Meters::new(LEAVES[0]), Meters::new(LEAVES[1] - 1.0), |_, film| film.leaves = 1.0);
        }
        Some(Self {
            stock,
            drive,
            points: Points::new(switch),
            stops: [sliding, fast],
            routes: [main, siding],
            faces: [straight, bent],
            asked: 4.0,
            braked: false,
            struck: false,
            aside: false,
            rested: 0.0,
        })
    }

    /// Where the leaves lie along the track, m.
    #[must_use]
    pub const fn lying() -> [f64; 2] {
        LEAVES
    }

    /// Asks for more speed up the track, or less of it and then down the track; the brakes come off.
    pub fn ask(&mut self, more: bool) {
        let [least, most] = ASKS;
        self.asked = (self.asked + if more { STEP } else { -STEP }).clamp(least, most);
        self.brake(false);
    }

    /// Its creep control on or off.
    pub const fn heed(&mut self) {
        self.drive.controlled = !self.drive.controlled;
    }

    /// Orders the blades over to the other route.
    pub fn throw(&mut self) {
        self.aside = !self.aside;
        self.points.throw(self.aside);
    }

    /// Lays a stone between a blade and its rail, or takes it out again and sends the machine at its order once more.
    pub fn stone(&mut self) {
        let laid = self.points.machine.stone.is_some();
        self.points.machine.stone = if laid { None } else { Some(0.4) };
        if laid {
            self.points.throw(self.aside);
        }
    }

    /// Puts its brakes on, and asks nothing more of its motors, or takes them off.
    pub fn brake(&mut self, on: bool) {
        self.braked = on;
        if on {
            self.asked = 0.0;
        }
        for (vehicle, design) in self.stock.vehicles.iter_mut().zip([SHUNTER, WAGON]) {
            let each = if on { SLOWS * design.mass() * RADIUS / f64::from(2 * design.axles) } else { 0.0 };
            for set in &mut vehicle.sets {
                set.set_brake(NewtonMeters::new(each));
            }
        }
    }

    /// Whether its brakes are on.
    #[must_use]
    pub const fn braked(&self) -> bool {
        self.braked
    }

    /// Its speed up the track.
    fn speed(&self) -> f64 {
        let world = &self.stock.world;
        let moves = |b: BodyId| Some((world.pose(b)?.rotation * DVec3::X).dot(world.velocity(b)?.0));
        self.stock.vehicles.first().and_then(|v| moves(v.body)).unwrap_or(0.0)
    }

    /// The stop on the route its leading wheelset is on: 0 for the straight one's, 1 for the siding's.
    fn before(&self) -> Option<usize> {
        let on = self.stock.sets().next()?.cursor().edge;
        self.routes.iter().position(|r| *r == on)
    }

    /// One step. True once it has stood, or lain derailed, long enough to be set back.
    pub fn step(&mut self) -> bool {
        let time = self.stock.world.settings().step;
        let speed = self.speed();
        let before = self.before();
        let Stock { world, vehicles, network, .. } = &mut self.stock;
        let Some(loco) = vehicles.first() else { return true };
        let mut fine = self.points.step(network, time);
        let asked = if self.asked.abs() > 0.0 { self.asked } else { 0.0 };
        fine &= self.drive.push(world, &loco.sets, (asked, speed), time);
        if let Some(stop) = before.and_then(|k| self.stops.get_mut(k)) {
            fine &= stop.prepare(world);
        }
        fine &= self.stock.step(|_| Railhead::Dry.adhesion());
        if let Some(stop) = before.and_then(|k| self.stops.get_mut(k)) {
            stop.finish(&self.stock.world);
            // The driver shuts off as the buffers strike, and brakes once the train has stood: they throw it back.
            if self.asked > 0.0 && stop.pushes().iter().any(|p| p.value() > 0.0) {
                (self.asked, self.struck) = (0.0, true);
            }
        }
        let speed = self.speed();
        if self.struck && speed <= 0.0 {
            self.struck = false;
            self.brake(true);
        }
        if let Some(loco) = self.stock.vehicles.first() {
            self.drive.settle(&self.stock.world, &loco.sets, speed, time);
        }
        let rests = (self.asked.abs() <= 0.0 && speed.abs() < HALT) || self.stock.derailed() > 0;
        self.rested = if rests { self.rested + time.value() } else { 0.0 };
        !fine || self.rested > RESTS
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let speed = self.speed();
        let sets = self.stock.vehicles.first().map(|v| v.sets.as_slice()).unwrap_or_default();
        let fastest = rims(&self.stock.world, sets).fold(0.0, f64::max);
        let machine = &self.points.machine;
        Reading {
            speed,
            asked: self.asked,
            amps: self.drive.amps().fold(0.0, |m, i| m.max(i.abs())),
            slip: fastest - speed.abs(),
            controlled: self.drive.controlled,
            braked: self.braked,
            proved: machine.proved(&self.stock.network).map(|leg| leg == Leg::Reverse),
            bar: machine.across(),
            draws: self.points.amps(),
            pushed: self.stops.iter().flat_map(BufferStop::pushes).map(Newtons::value).sum(),
            slid: self.stops.first().map_or(0.0, |s| s.slid().value()),
            derailed: self.stock.derailed(),
        }
    }

    /// Its motors, leading first, to draw.
    #[must_use]
    pub fn motors(&self) -> Vec<Geared> {
        let sets = self.stock.vehicles.first().map(|v| v.sets.as_slice()).unwrap_or_default();
        let shafts = Drive::shafts(&self.stock.world, sets);
        let geared = |(set, [turned, rate]): (&kn_couple_traction::Wheelset, [f64; 2])| Geared {
            axle: set.axle().body,
            turned,
            rate,
            ratio: power::RATIO,
        };
        sets.iter().zip(shafts).map(geared).collect()
    }

    /// The point machine, to draw: how far its motor has turned, rad, and how fast, rad/s, and how far across its blades
    /// stand, a share of their stroke; and where the turnout's toe is, m.
    #[must_use]
    pub fn machine(&self) -> ([f64; 2], f64, f64) {
        let (turned, rate) = self.points.machine.shaft();
        ([turned.value(), rate.value()], self.points.machine.across(), APPROACH)
    }

    /// Where each stop's face stands now, and the way its track runs out through it.
    #[must_use]
    pub fn faces(&self) -> [(DVec3, DVec3); 2] {
        let [(straight, out), bent] = self.faces;
        let slid = self.stops.first().map_or(0.0, |s| s.slid().value());
        [(straight + out * slid, out), bent]
    }

    /// Its buffer heads, to draw: where each stands and the way it faces, the shunter's front pair pressed by its stop and the four between it and
    /// its wagon by one another.
    #[must_use]
    pub fn buffers(&self) -> Vec<(DVec3, DVec3)> {
        let [out, high, side] = HEAD;
        let between = self.stock.screws.first().map_or([0.0; 2], |s| s.closures().map(Meters::value));
        let struck = self.stops.each_ref().map(|s| s.closures().map(Meters::value));
        let front = [0, 1].map(|k: usize| struck.iter().filter_map(|c| c.get(k)).fold(0.0, |m: f64, c| m.max(*c)));
        let mut heads = Vec::new();
        for (n, (vehicle, deck)) in self.stock.vehicles.iter().zip([SHUNTER.deck, WAGON.deck]).enumerate() {
            let Some(pose) = self.stock.world.pose(vehicle.body) else { continue };
            // Two heads share what they are pressed by.
            let ends = if n == 0 {
                [(1.0, front, 1.0), (-1.0, between, 0.5)]
            } else {
                [(1.0, between, 0.5), (-1.0, [0.0; 2], 0.0)]
            };
            for (end, pressed, share) in ends {
                for (z, pressed) in [side, -side].into_iter().zip(pressed) {
                    let point = DVec3::new(end * (out - share * pressed), high - deck, z);
                    heads.push((pose.transform_point(point), pose.rotation * (DVec3::X * end)));
                }
            }
        }
        heads
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.stock.world
    }

    /// Its wheelsets' bodies, to draw their wheels.
    #[must_use]
    pub fn axles(&self) -> Vec<BodyId> {
        self.stock.axles()
    }

    /// The track, to draw.
    #[must_use]
    pub const fn network(&self) -> &Network {
        &self.stock.network
    }

    /// Where the locomotive is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}
