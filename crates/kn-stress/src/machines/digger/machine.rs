//! The digger as T1's trench has it: its engine turning its pump, its operator's levers opening its bank, its rams and
//! motors working its arm, its house and its tracks.

use std::sync::{Arc, Mutex, PoisonError};

use kn_couple_damage::{CentreJoint, WornPin};
use kn_couple_terrain::Shoe;
use kn_couple_traction::Laid;
use kn_engine::engine::Engine;
use kn_engine::governor::Governor;
use kn_math::{DQuat, DVec3};
use kn_net::fluid::{BreakerSpec, DIESEL};
use kn_physics::{BodyId, World};
use kn_storage::tank::{Shape, TankSpec};
use kn_terrain::Commit;
use kn_terrain_world::{GRAVITY, MacroMap, World as Ground};
use kn_units::{Meters, NewtonMeters, Radians};
use kn_wear::slew::{SlewRing, SlewSpec};

use super::super::oil_tank::Site;
use super::build::{self, BUCKET_MASS, Frame};
use super::oil::{Oil, RATED, slew_flow, travel_flow};
use super::operator::{Asked, Leg, Operator, Seen, wrapped};
use super::{look, pins};
use crate::Hasher;
use crate::machines::hydrostat::{turning, work};
use crate::machines::plumbed::Plumbed;
use crate::machines::specs::four_five;
use crate::save::part;
use crate::seen::Moving;
use crate::terrain::trench::{BUCKET, Carrier, Excavator, LIP, POURING, STAND, start, wielded};
use crate::traction::crawler::{Undercarriage, near, set_down};
use crate::traction::excavator::machine::SPEC;

/// How near its place along the trench it must stand to dig, and how far off it may be before it travels again, m; how
/// fast it closes on it, 1/s, and its speed at most, m/s (a 20 t crawler's low range, 0.9 m/s).
const THERE: [f64; 2] = [0.05, 0.3];
const CLOSE: f64 = 1.5;
const TRAVEL: f64 = 0.8;
/// How fast it turns on its tracks at most, rad/s.
const TURN: f64 = 0.2;
/// How far off its trench's line it may stand, and how far askew of it, before it sets itself right, and how near it then
/// comes to them: m, and rad. A person can leave it anywhere.
const ASIDE: [f64; 2] = [0.1, 0.3];
const ASKEW: [f64; 2] = [0.03, 0.2];
/// How near its target the teeth count as there, m: as its operator places them.
const REACH: f64 = 0.06;
/// Where it tips, m: this much nearer than the segment's middle, so it carries a full bucket at 4.8 m from its slewing ring
/// and not at 6.3; and a truck stands this much farther out than the spoil line, clear of its counterweight, whose
/// corners sweep 3.0 m from the ring.
const PLACES: [f64; 2] = [2.0, 1.0];
/// How much higher than it carried it he holds the bucket to tip it, m: its teeth, which swing down as it opens, stay out
/// of the heap.
const CLEAR: f64 = 1.0;
/// The bucket's floor's slope down to its teeth past which its soil runs out, as the sine of it: 40°, over every soil's
/// angle of repose here.
const RUNS: f64 = 0.643;
/// The bucket's floors' numbers in the terrain's commits, from the undercarriages' own.
const FLOOR_ID: u32 = 2_000_000;
/// What of the bucket's floor bears on the ground, m: its length from its back, and its width.
const BEARING: [f64; 2] = [0.6, 0.8];
/// How level it must be to bear, as the cosine of its lean: about 35°, past which its teeth or its back are what is in the
/// ground.
const FLAT: f64 = 0.82;
/// A track's parking brake, N m: over what holds the machine on its steepest slope (`machines/digger/oil.rs`'s drawbar).
const BRAKE: f64 = 40e3;

/// What the digger is doing, for the scene and the lab to read.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Reading {
    /// The engine's speed, rpm, and the pump's stroke (0 to 1), pressure, bar, flow, L/min, and torque, N m.
    pub rpm: f64,
    /// The pump's stroke.
    pub stroke: f64,
    /// Its pressure rise, bar.
    pub bar: f64,
    /// Its flow, L/min.
    pub flow: f64,
    /// Its torque on the crank, N m.
    pub torque: f64,
    /// Its oil's temperature, °C, and viscosity, mm²/s.
    pub oil: (f64, f64),
    /// The angles of the slewing ring, the boom, the stick and the bucket, rad.
    pub angles: [f64; 4],
    /// The rams' forces, N: the boom's two, the stick's, the bucket's.
    pub rams: Vec<f64>,
    /// The teeth, world, and how far they lag the point their operator leads them by, m.
    pub teeth: DVec3,
    /// That lag.
    pub lag: f64,
    /// The chassis's centre and its tilt from level, rad.
    pub at: DVec3,
    /// That tilt.
    pub tilt: f64,
    /// How far each track's sprocket has turned, rad: the left one's (−z), then the right one's.
    pub hubs: [f64; 2],
    /// The ground's push up on the bucket's floor, N.
    pub floor: f64,
    /// What gets by its centre joint's seals, the top one's first, L/min; that one's, less than nought, is on the ground.
    pub passes: Vec<f64>,
    /// How loose its stick's, its bucket's, its rocker's and its link's pins are in their bushes, m: none until they knock.
    pub plays: Vec<f64>,
    /// Its breaker, where it has one: its blows a second, the energy of each that its chisel gets, J, and all it has struck.
    pub breaker: Option<(f64, f64, u64)>,
    /// Network steps that failed or did not converge.
    pub unsolved: u32,
    /// Its slewing ring: the play a dial gauge reads at the rim, mm, the lash in its teeth, degrees, how many of its
    /// bolts have broken, and whether its maker would condemn it.
    pub ring: (f64, f64, u32, bool),
}

/// The air its engine draws at its rating, kg/s.
const AIR: f64 = 0.17;
/// Its tank in the house beside its engine, its pick-up in the middle of its floor, and the fuel in it, L.
const TANK: TankSpec = TankSpec {
    shape: Shape::Box,
    size: DVec3::new(0.8, 0.9, 0.55),
    density: DIESEL.density.value(),
    baffles: 1,
    walls: 0,
    pickup: DVec3::new(0.05, -0.42, 0.0),
};
const FUEL: f64 = 300.0;
/// How long it is left out, h.
const WEEKEND: u32 = 60;

/// The parts of a digger its save keeps besides its network's.
#[derive(serde::Serialize, serde::Deserialize)]
struct Kept {
    engine: Engine,
    tracks: Undercarriage,
    operator: Operator,
    target: (DVec3, f64, Leg),
    travels: bool,
    /// The bucket's floor on the ground: the arm can press it down and lift the machine on it.
    floor: Shoe,
    /// Its arm's pins.
    pins: Vec<WornPin>,
}

/// A 20 t excavator's slewing ring: a metre across its raceway, rated for 0.9 MN m, new at 0.25 mm of play and
/// condemned at 1.2, on 30 bolts.
const DIGGER_RING: SlewSpec = SlewSpec {
    raceway: Meters::new(1.00),
    teeth: Meters::new(1.10),
    rated: NewtonMeters::new(0.9e6),
    play: Meters::new(0.25e-3),
    condemn: Meters::new(1.2e-3),
    bolts: 30,
};

/// What a full bucket of soil weighs, kg: a cubic metre of dug earth.
const FULL: f64 = 1_800.0;

/// A pinion running through a ring's lash: `at` is how far through it stands, rad, `h` the step, and the rate it
/// passes on is nothing until the lash is taken up the way it is going.
fn through(at: &mut f64, lash: f64, rate: f64, h: f64) -> f64 {
    let half = 0.5 * lash.max(0.0);
    *at = (*at + rate * h).clamp(-half, half);
    if (rate > 0.0 && *at >= half) || (rate < 0.0 && *at <= -half) { rate } else { 0.0 }
}

/// A digger.
pub struct Digger {
    frame: Frame,
    oil: Oil,
    /// Its trench's middle line, z.
    line: f64,
    /// Its engine's own circuits, and the fuel in its house.
    room: Plumbed,
    kept: Kept,
    gauge: Gauge,
    /// The levers in its operator's hands, where they work the arm by feel and not to a place.
    felt: Option<Hands>,
    /// Its slewing ring, and how far through the lash in its teeth the motor's pinion stands, rad.
    ring: SlewRing,
    through: f64,
    /// How far the house turned in the last step, rad.
    turned: f64,
}

/// What whoever watches a digger shares with it: its instruments, and the levers, once a person takes them.
#[derive(Clone, Debug, Default)]
pub(crate) struct Cab {
    pub reading: Reading,
    pub hands: Option<Hands>,
    /// Where it has just been left over a weekend, its operator not yet back.
    pub left: Option<Site>,
    /// Where it has just been worked a season, with sand on its centre joint and no grease in its pins.
    pub season: bool,
    /// How many turns its slewing ring has just been worked, to set a used machine up.
    pub worn: f64,
}

/// [`Cab`], shared.
pub(crate) type Gauge = Arc<Mutex<Cab>>;

/// The levers in a person's hands, each −1 to 1 of its most: the house's slewing (left), the boom (up), the stick (out),
/// the bucket (open), the tracks' speed (ahead) and their turning (left).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hands {
    /// Slew, boom, stick, bucket.
    pub arm: [f64; 4],
    /// Ahead, and left.
    pub tracks: [f64; 2],
    /// The pedal of what it has in its bucket's place: a breaker strikes with it down, a grapple closes, and opens with it at −1.
    pub pedal: f64,
}

impl Digger {
    /// Whether its bucket lies with its floor on the ground.
    fn lies_flat(&self, world: &World, ground: &Ground) -> bool {
        world
            .pose(self.frame.bodies.bucket)
            .is_some_and(|pose| (pose.rotation * DVec3::Y).y > FLAT && near(ground, pose, &self.kept.floor))
    }

    /// A digger numbered `id` on the trench along `line` of `map`, its chassis ahead of the first segment's face, its
    /// house looking back over it with its teeth at the first pass's start; and its bucket, made by `bucket`.
    pub fn new(
        world: &mut World,
        map: &MacroMap,
        (id, line): (u32, f64),
        bucket: &dyn Fn(&mut World, kn_physics::Pose) -> Option<BodyId>,
    ) -> Option<(Self, BodyId)> {
        let pose = set_down(map, (STAND, line), &SPEC.feet(build::CHASSIS.y))?;
        let there = pose.inverse().transform_point(start(line)) - DVec3::Y * (0.5 * build::CHASSIS.y);
        let slew = libm::atan2(-there.z, there.x);
        let teeth = [libm::hypot(there.x, there.z) - build::FOOT.x, there.y - build::FOOT.y];
        let mut frame = build::frame(world, (id, pose), (slew, teeth), RATED, bucket)?;
        let tracks = build::tracks(world, (frame.bodies.chassis, pose), SPEC, id)?;
        let [left, right] = tracks.hubs() else { return None };
        frame.sprockets = [left, right].into_iter().filter_map(|j| Some(world.joint_bodies(*j)?.1)).collect();
        let oil = Oil::new(&frame, [*left, *right])?;
        // Rated power at 2,000 rpm, 7 % over it with no load.
        let governor = Governor::placed(1.07 * RATED, 0.07, 3.0, 600.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let room = Plumbed::new(frame.bodies.house, &engine, (AIR, RATED, RATED), (TANK, FUEL))?;
        let bucket = frame.bodies.bucket;
        let target = (start(line), 0.0, Leg::Enter);
        // Its floor behind its teeth, clear of the cells they are still cutting.
        let beneath = DVec3::new(-0.5 * (BUCKET.x - BEARING[0]), -0.5 * BUCKET.y, 0.0);
        let floor = Shoe::pan(world, (bucket, FLOOR_ID + id), beneath, BEARING.map(Meters::new)).ok()?;
        let pins = pins::new(frame.wears);
        let kept = Kept { engine, tracks, operator: Operator::default(), target, travels: false, floor, pins };
        let ring = SlewRing::new(DIGGER_RING);
        Some((
            Self { frame, oil, line, room, kept, gauge: Gauge::default(), felt: None, ring, through: 0.0, turned: 0.0 },
            bucket,
        ))
    }

    /// The paving that lies on the ground for the coming step.
    pub(super) fn paved(&mut self, laid: &Laid) {
        self.kept.tracks.paved(laid);
    }

    /// Fits it with a breaker of `spec` in its bucket's place.
    pub(super) fn fit(&mut self, spec: BreakerSpec) {
        self.oil.fit(spec);
    }

    /// Its oil: what its breaker is on.
    pub(super) const fn oil(&mut self) -> &mut Oil {
        &mut self.oil
    }

    /// What whoever watches it shares with it, and its frame.
    pub(super) fn shares(&self) -> (Gauge, Frame) {
        (Arc::clone(&self.gauge), self.frame.clone())
    }

    /// Where its operator is to take a breaker's teeth, how fast, m/s; and the levers instead, where he works by feel.
    pub(super) const fn peck(&mut self, (to, speed): (DVec3, f64), felt: Option<Hands>) {
        self.kept.target = (to, speed, Leg::Peck);
        self.felt = felt;
    }

    /// The machine as its operator sees it.
    fn seen(&self, world: &World) -> Option<Seen> {
        let house = world.pose(self.frame.bodies.house)?;
        Some(Seen { house, angles: self.angles(world) })
    }

    /// The angles of the slewing ring, the boom, the stick and the bucket, rad.
    #[must_use]
    pub fn angles(&self, world: &World) -> [f64; 4] {
        let mut out = self.frame.built;
        for (a, j) in out.iter_mut().zip(self.frame.joints) {
            *a += turning(world, j).0;
        }
        out
    }

    /// What it is doing.
    #[must_use]
    pub fn read(&self, world: &World) -> Reading {
        let rpm = turning(world, self.frame.crank).1 * 30.0 / core::f64::consts::PI;
        let c = &self.oil.coupled;
        let pump = self.oil.pump();
        let teeth = world.pose(self.frame.bodies.bucket).map_or(DVec3::ZERO, |p| p.transform_point(LIP));
        let chassis = world.pose(self.frame.bodies.chassis);
        Reading {
            rpm,
            teeth,
            lag: self.kept.operator.lead().map_or(0.0, |l| (l - teeth).length()),
            at: chassis.map_or(DVec3::ZERO, |p| p.position),
            tilt: chassis.map_or(0.0, |p| libm::acos((p.rotation * DVec3::Y).y.clamp(-1.0, 1.0))),
            stroke: pump.map_or(0.0, |p| p.stroke()),
            bar: pump.map_or(0.0, |p| p.rise().value() / 1e5),
            flow: pump.map_or(0.0, |p| p.flow().value() * 6e4),
            oil: self.oil.warm.reads(),
            torque: pump.map_or(0.0, |p| p.torque().value()),
            angles: self.angles(world),
            rams: self.oil.forces(),
            hubs: self
                .kept
                .tracks
                .hubs()
                .iter()
                .map(|j| turning(world, *j).0)
                .collect::<Vec<_>>()
                .try_into()
                .unwrap_or([0.0; 2]),
            floor: self.kept.floor.force(world).map_or(0.0, |n| n.value()),
            plays: self.kept.pins.iter().map(|p| p.play().value()).collect(),
            passes: self.oil.passes(),
            breaker: self.oil.hammer().map(|b| (b.rate().value(), b.struck().1.value(), b.total())),
            unsolved: c.failures + c.unconverged,
            ring: {
                let r = self.ring.reading();
                (r.play, r.slack, r.broken, r.condemned)
            },
        }
    }

    /// The tracks' share of the levers: toward `x` along the trench, straight along it; both nought once it stands
    /// there. Its speed and turning rate, m/s and rad/s. Left off the line, it turns to face its place there, or away from
    /// it if that is nearer, goes to it, and turns along the trench again.
    fn travel(&mut self, world: &World, x: f64) -> Option<(f64, f64)> {
        let pose = world.pose(self.frame.bodies.chassis)?;
        let (miss, aside) = (x - pose.position.x, self.line - pose.position.z);
        let ahead = pose.rotation * DVec3::X;
        let yaw = libm::atan2(-ahead.z, ahead.x);
        let k = usize::from(!self.kept.travels);
        let past = |off: f64, [near, far]: [f64; 2]| off.abs() > if k == 0 { near } else { far };
        let stray = past(aside, ASIDE);
        self.kept.travels = past(miss, THERE) || stray || past(yaw, ASKEW);
        if !self.kept.travels {
            return None;
        }
        let turn = |off: f64| (off * CLOSE).clamp(-TURN, TURN);
        if !stray {
            return Some(((miss * CLOSE).clamp(-TRAVEL, TRAVEL) * libm::cos(yaw), turn(-wrapped(yaw))));
        }
        let to = wrapped(libm::atan2(-aside, miss) - yaw);
        let (way, off) = if libm::cos(to) < 0.0 { (-1.0, wrapped(to + core::f64::consts::PI)) } else { (1.0, to) };
        // It drives once it faces within a fifth of a radian of its way.
        let facing = (1.0 - off.abs() / 0.2).max(0.0);
        Some((way * facing * (libm::hypot(miss, aside) * CLOSE).min(TRAVEL), turn(off)))
    }

    /// Wears its slewing ring by the angle the house turned in the last step, under the moment its arm makes: the
    /// arm's own weight at half its reach and a full bucket at the whole of it, which is the duty a ring is rated
    /// for.
    fn wear(&mut self, world: &World) {
        let (Some(house), Some(bucket)) = (world.pose(self.frame.bodies.house), world.pose(self.frame.bodies.bucket))
        else {
            return;
        };
        let teeth = bucket.transform_point(LIP) - house.position;
        let reach = libm::hypot(teeth.x, teeth.z);
        let arm = (build::BOOM_MASS + build::STICK_MASS) * 0.5 * reach;
        let load = (BUCKET_MASS + FULL) * reach;
        self.ring.turn(NewtonMeters::new(GRAVITY * (arm + load)), Radians::new(self.turned));
        self.turned = 0.0;
    }

    /// Wears its ring as `turns` turns of a loaded house would, for a used machine.
    pub fn wear_ring(&mut self, turns: f64) {
        self.ring.worn(turns, NewtonMeters::new(0.8 * DIGGER_RING.rated.value()));
    }

    /// The levers' flows for the joints' rates, `asked`, and the tracks', `travel`.
    fn levers(&mut self, asked: &Asked, travel: Option<(f64, f64)>, h: f64) {
        let [asks, ..] = asked.rates;
        // Its slewing ring's teeth hold their lash: the motor turns the pinion through it before the house follows.
        let slew = through(&mut self.through, self.ring.slack().value(), asks, h);
        self.turned = slew.abs() * h;
        let [boom, stick, bucket] = asked.rods;
        // Each ram's flow goes in at the end that moves it: the cap's whole bore out, the ring around the rod in.
        let flow = |v: f64, k: usize, count: f64| {
            let Some(act) = self.frame.rams.get(k) else { return 0.0 };
            let crate::scenes::machine::Drive::Cylinder { bore, rod, .. } = act.drive else { return 0.0 };
            let quarter = 0.25 * core::f64::consts::PI;
            count * v * quarter * if v > 0.0 { bore * bore } else { bore * bore - rod * rod }
        };
        let gauge = SPEC.gauge;
        // The belt under a track at `z` runs back at the hull's speed there, `v + ω z`; the sprocket turns against it.
        let track = |z: f64| travel.map_or(0.0, |(v, w)| -(v + w * z) / SPEC.radius);
        let flows = [
            slew_flow(slew),
            flow(boom, 0, 2.0),
            flow(stick, 2, 1.0),
            flow(bucket, 3, 1.0),
            travel_flow(track(-gauge)),
            travel_flow(track(gauge)),
        ];
        self.oil.ask(flows);
        for side in 0..2 {
            let brake = if travel.is_some() { 0.0 } else { BRAKE };
            self.kept.tracks.brake(side, NewtonMeters::new(brake));
        }
    }

    /// The engine's step, the network's solve and every drive on its joint.
    fn power(&mut self, world: &mut World) {
        let h = world.settings().step.value();
        let _ = work(world, (&mut self.oil.coupled, &mut self.kept.engine, Some(&mut self.room)), self.frame.crank, h);
    }
}

impl Carrier for Digger {
    fn prepare(&mut self, world: &mut World, ground: &Ground, x: f64) {
        self.kept.tracks.prepare(world, ground);
        let flat = self.lies_flat(world, ground);
        let floor = &mut self.kept.floor;
        let _ = if flat { floor.prepare(world, ground) } else { floor.lift(world) };
        let h = world.settings().step.value();
        let Some(seen) = self.seen(world) else { return };
        let hands = self.gauge.lock().unwrap_or_else(PoisonError::into_inner).hands;
        if let Some(hands) = hands.or(self.felt) {
            let asked = self.kept.operator.by_hand(&seen, hands.arm, h);
            let [ahead, left] = hands.tracks.map(|t| t.clamp(-1.0, 1.0));
            let travel = (ahead != 0.0 || left != 0.0).then_some((ahead * TRAVEL, left * TURN));
            self.levers(&asked, travel, h);
            self.wear(world);
            self.power(world);
            return;
        }
        let travel = if self.kept.tracks.down() { self.travel(world, x) } else { None };
        // He moves the arm once the machine stands on its tracks. While it travels he leaves its levers alone, so the
        // arm goes along with it, and takes the teeth up again from where they are when it stands.
        let (to, speed, leg) = self.kept.target;
        let asked = if travel.is_some() {
            self.kept.operator.by_hand(&seen, [0.0; 4], h)
        } else {
            let speed = if self.kept.tracks.down() { speed } else { 0.0 };
            self.kept.operator.work(&seen, (to, speed, leg), h)
        };
        self.levers(&asked, travel, h);
        self.wear(world);
        self.power(world);
    }

    fn foresee(&mut self, world: &World, ground: &Ground) {
        self.kept.tracks.foresee(world, ground);
        if self.lies_flat(world, ground) {
            self.kept.floor.foresee(world, ground);
        }
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let mut out = Vec::new();
        self.kept.tracks.commits(world, ground, &mut out);
        out.extend(self.kept.floor.commits(world, ground));
        out
    }

    fn rest(&mut self, world: &mut World) {
        let h = world.settings().step.value();
        self.oil.coupled.settle(world, h);
        self.oil.coupled.commit();
        self.oil.heat(h, turning(world, self.frame.joints[0]).0);
        let (left, season, worn) = {
            let mut cab = self.gauge.lock().unwrap_or_else(PoisonError::into_inner);
            (cab.left.take(), core::mem::take(&mut cab.season), core::mem::take(&mut cab.worn))
        };
        if season {
            self.oil.season();
            pins::season(&mut self.kept.pins, false);
        }
        if worn > 0.0 {
            self.wear_ring(worn);
        }
        pins::step(&mut self.kept.pins, world);
        if let Some(site) = left {
            self.oil.warm.stand(DQuat::IDENTITY, DVec3::ZERO, site.day());
            self.oil.warm.soak(&mut self.oil.coupled.net, WEEKEND);
        }
        let reading = self.read(world);
        self.gauge.lock().unwrap_or_else(PoisonError::into_inner).reading = reading;
    }

    fn show(&self, world: &World, out: &mut Moving) {
        out.tracks.push(self.kept.tracks.seen(world));
        // Its engine's crank turns inside the house, where nobody sees the solver's box for it.
        out.clad.extend(world.joint_bodies(self.frame.crank).map(|(_, crank)| crank));
        look::show(&self.frame, world, out);
    }

    fn ears(&self) -> Option<[DVec3; 2]> {
        Some(look::ears())
    }

    fn describe(&self) -> String {
        let r = self.gauge.lock().unwrap_or_else(PoisonError::into_inner).reading.clone();
        let ring = match (r.ring.3, r.ring.2) {
            (_, bolts) if bolts > 0 => format!(", its slewing ring condemned, {bolts} bolts gone"),
            (true, _) => ", its slewing ring condemned".to_owned(),
            (false, _) => String::new(),
        };
        let lost = if r.unsolved > 0 { format!(", {} steps unsolved", r.unsolved) } else { String::new() };
        format!(
            "engine {:.0} rpm, pump {:.0} bar {:.0} L/min, oil at {:.0} °C{ring}{lost}",
            r.rpm, r.bar, r.flow, r.oil.0
        )
    }

    fn holds(&self) -> Option<BodyId> {
        Some(self.frame.bodies.house)
    }

    fn work(&mut self, target: DVec3, speed: f64, leg: u32) -> bool {
        let leg = match leg {
            0 | 1 => Leg::Enter,
            2 => Leg::Dig,
            _ if leg >= POURING => Leg::Tip,
            _ => Leg::Carry,
        };
        let lift = if leg == Leg::Tip { DVec3::Y * CLEAR } else { DVec3::ZERO };
        self.kept.target = (target + lift, speed, leg);
        true
    }

    fn open(&self, world: &World) -> bool {
        world.pose(self.frame.bodies.bucket).is_some_and(|p| (p.rotation * DVec3::X).y < -RUNS)
    }

    fn by_hand(&self) -> bool {
        self.gauge.lock().unwrap_or_else(PoisonError::into_inner).hands.is_some()
    }

    fn reach(&self) -> f64 {
        REACH
    }

    fn places(&self) -> [f64; 2] {
        PLACES
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        let net = self.oil.coupled.net.save().map_err(|e| format!("saving a digger's network: {e}"))?;
        let groups = self.oil.coupled.save_groups().map_err(|e| format!("saving a digger's port groups: {e}"))?;
        let oil = self.oil.warm.oil.save().map_err(|e| format!("saving a digger's oil: {e}"))?;
        part::write(&(&self.kept, net, groups, self.room.save()?, oil, &self.oil.joint), "a digger")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (kept, net, groups, room, oil, joint): (Kept, Vec<u8>, Vec<u8>, Vec<u8>, Vec<u8>, CentreJoint) =
            part::read(bytes, "a digger")?;
        self.oil.joint = joint;
        self.room.load(&room)?;
        self.oil.coupled.net.load(&net).map_err(|e| format!("reading a digger's network: {e}"))?;
        self.oil.coupled.load_groups(&groups).map_err(|e| format!("reading a digger's port groups: {e}"))?;
        self.oil.warm.oil.load(&oil).map_err(|e| format!("reading a digger's oil: {e}"))?;
        self.kept = kept;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        for v in self.kept.operator.lead().unwrap_or(DVec3::ZERO).to_array() {
            h.f64(v);
        }
        h.u64(u64::from(self.kept.travels));
        for f in self.oil.forces() {
            h.f64(f);
        }
    }
}

/// One digger on the trench along `line` of `map`, numbered `id`, as a terrain machine; its instruments, and its frame.
pub(crate) fn digger(world: &mut World, map: &MacroMap, (id, line): (u32, f64)) -> Option<(Excavator, Gauge, Frame)> {
    let mut seen = None;
    let dig = wielded(world, (id, line, BUCKET_MASS), |world, bucket| {
        let (d, body) = Digger::new(world, map, (id, line), bucket)?;
        seen = Some((Arc::clone(&d.gauge), d.frame.clone()));
        Some((Box::new(d), body))
    })?;
    let (gauge, frame) = seen?;
    Some((dig, gauge, frame))
}
