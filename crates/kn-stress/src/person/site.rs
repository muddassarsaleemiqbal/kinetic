//! A person scene's world: the bodies in one `kn-physics` world, the people's physiology and the crowd in a
//! `kn-person` world, and each worker's task, stepped at 240 Hz in the design's order (`person.md` §6.6): the
//! controllers set the drives, the world steps, the tasks move on, and the person world counts the step (the crowd
//! at 30 Hz, physiology at 1 Hz).

mod heated;
mod keep;

pub use keep::round_trip;

use std::time::Instant;

use kn_couple_person::Posture;
use kn_couple_person::lod::Near;
use kn_math::DVec3;
use kn_person::body::Segment;
use kn_person::crowd::{AgentId, Crowd, LodPolicy, Transition};
use kn_person::physio::Activity;
use kn_person::physio::metabolic::Surface;
use kn_person::physio::thermal::{Surroundings, Wet};
use kn_person::{PersonId, PersonWorld};
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_units::{Amps, Kelvin, Kilograms, Meters, MetersPerSecond};
use kn_weather_lightning::{Earth, Shock, Stroke};
use rayon::prelude::*;

use self::heated::Heated;
use super::athletes::Athletes;
use super::cab::Cab;
use super::climber::Climber;
use super::deck::{Deck, Rider};
use super::doorman::Doorman;
use super::driver::Driver;
use super::lane::LaneKind;
use super::live::Live;
use super::pinned::Pinned;
use super::pusher::Pusher;
use super::shaft::Shafts;
use super::slopes::Sloper;
use super::tools::Tools;
use super::tram::Tram;
use super::walker::Walker;
use crate::Hasher;

/// The steps in a 60 fps frame: four of 240 Hz.
pub const STEPS_PER_FRAME: u32 = 4;
/// The least people a thread looks round for: a look takes some 100 µs.
const ASIDE: usize = 2;
/// Steps in a second.
const SECOND: u64 = 240;
/// The river's and the ford's water: a stream in spring, 6 °C.
const MELTWATER: Kelvin = match Kelvin::new(279.15) {
    Some(k) => k,
    None => Kelvin::STANDARD_AMBIENT,
};

/// What a frame cost, ms, by part.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SiteSplit {
    /// The person crates' controllers: balance, walking, reaching and holding, setting the drives.
    pub control: f64,
    /// The world's step: the bodies, their drives and rows, the platforms.
    pub physics: f64,
    /// The person world: the crowd's ticks and the physiology.
    pub crowd: f64,
}

impl SiteSplit {
    /// The person's share: the controllers, the crowd and the bodies' step (the world holds little else).
    #[must_use]
    pub fn person(&self) -> f64 {
        self.control + self.physics + self.crowd
    }
}

/// What has happened on the site so far.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Tally {
    /// Laps walked to the end of a run.
    pub laps: u32,
    /// Falls.
    pub falls: u32,
    /// People with a full body.
    pub full: usize,
    /// Crowd people in the reduced body.
    pub reduced: usize,
    /// Seated operators (the reduced seated body).
    pub seated: usize,
    /// The crowd by level: full, reduced, kinematic, statistical.
    pub crowd: [usize; 4],
    /// The crowd's level changes.
    pub changes: usize,
}

/// A person scene.
#[expect(missing_debug_implementations, reason = "the world has no `Debug`")]
pub struct Site {
    world: World,
    party: Party,
}

/// The people on a site and what they do: everything a person scene holds but its multibody world. Stepped round the
/// world's own step ([`Party::before`], [`Party::after`]), so other systems can share the world (`crate::shared`).
#[expect(missing_debug_implementations, reason = "the person world has no `Debug`")]
pub struct Party {
    people: PersonWorld,
    walkers: Vec<(Walker, PersonId)>,
    decks: Vec<Deck>,
    /// What drives through the crowd.
    trams: Vec<Tram>,
    riders: Vec<(Rider, PersonId)>,
    cabs: Vec<(Cab, PersonId)>,
    drivers: Vec<(Driver, PersonId)>,
    climbers: Vec<(Climber, PersonId)>,
    pushers: Vec<(Pusher, PersonId)>,
    climate: Vec<(usize, Surroundings)>,
    /// The workers who stand in the rain.
    rained: Vec<(usize, Wet)>,
    /// The cab the seated ones sit in, where it has a climate of its own.
    heated: Option<Heated>,
    /// A worker at a cab's door, where there is one.
    doorman: Option<(Doorman, PersonId)>,
    /// The workers at live machines, where there are any.
    live: Option<Live>,
    /// The workers at drive shafts, where there are any.
    shafts: Option<Shafts>,
    /// The workers on slopes too steep to walk.
    slopers: Vec<(Sloper, PersonId)>,
    /// The workers with tools in their hands, where there are any.
    tools: Option<Tools>,
    /// Those who run, jump and crouch, where there are any.
    athletes: Option<Athletes>,
    push: Option<(usize, DVec3)>,
    /// The cabs' operators are asked to take their belts off, or put them on.
    unbuckles: bool,
    /// The wind blower, and whether P2's storm blows.
    gale: super::Gale,
    storm: bool,
    /// The worker a block is asked for over.
    block: Option<usize>,
    /// The worker to be pinned under a load, or freed.
    pinning: Option<usize>,
    /// The worker under a load.
    pinned: Option<Pinned>,
    near: Near,
    observer: Observer,
    changes: Vec<Transition>,
    changed: usize,
    steps: u64,
}

/// Where the camera is, which the crowd's levels are reckoned from.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Observer {
    /// Still at a point.
    At(DVec3),
    /// Swinging along x through the origin, `±amplitude` m over `period` s.
    Swinging {
        /// The swing's half width, m.
        amplitude: f64,
        /// Its period, s.
        period: f64,
    },
}

impl Observer {
    /// Where it is at time `t`.
    #[must_use]
    pub fn at(&self, t: f64) -> DVec3 {
        match *self {
            Self::At(p) => p,
            Self::Swinging { amplitude, period } => {
                DVec3::new(amplitude * kn_math::det::sin(core::f64::consts::TAU * t / period), 0.0, 0.0)
            }
        }
    }
}

/// The collision group of a crowd person's body: one of their own.
fn crowd_group(id: AgentId) -> u32 {
    1_000_000_u32.saturating_add(id.0)
}

/// The ground for the crowd and the observer, where nothing else gives it: level.
fn level(_: f64, _: f64) -> f64 {
    0.0
}

impl Party {
    /// No one, and no crowd.
    #[must_use]
    pub fn new() -> Self {
        let crowd = Crowd::new(Vec::new(), &[], LodPolicy::DESIGN);
        Self {
            people: PersonWorld::new(crowd),
            walkers: Vec::new(),
            decks: Vec::new(),
            trams: Vec::new(),
            riders: Vec::new(),
            cabs: Vec::new(),
            drivers: Vec::new(),
            climbers: Vec::new(),
            pushers: Vec::new(),
            climate: Vec::new(),
            rained: Vec::new(),
            heated: None,
            doorman: None,
            live: None,
            shafts: None,
            slopers: Vec::new(),
            tools: None,
            athletes: None,
            push: None,
            unbuckles: false,
            gale: super::Gale::default(),
            storm: false,
            block: None,
            pinning: None,
            pinned: None,
            near: Near::new(),
            observer: Observer::At(DVec3::ZERO),
            changes: Vec::new(),
            changed: 0,
            steps: 0,
        }
    }

    /// Puts `crowd` on the site, its levels reckoned from `observer`: before anyone else is added, whose physiology
    /// the person world it replaces would hold.
    pub fn set_crowd(&mut self, crowd: Crowd, observer: Observer) {
        self.people = PersonWorld::new(crowd);
        self.observer = observer;
    }

    /// The crowd's people in bodies here.
    #[must_use]
    pub fn near(&self) -> &Near {
        &self.near
    }

    /// The camera's place now.
    #[must_use]
    pub fn observer(&self) -> DVec3 {
        self.observer.at(crate::time_of(self.steps, crate::DT_COUPLED))
    }

    /// Adds a worker.
    pub fn add_walker(&mut self, walker: Walker) {
        let id = self.people.add(walker.person.layout().build);
        self.walkers.push((walker, id));
    }

    /// Adds a moving deck, driven by its motion from now on.
    pub fn add_deck(&mut self, deck: Deck) {
        self.decks.push(deck);
    }

    /// The trams among the crowd.
    pub fn trams(&self) -> impl Iterator<Item = &Tram> {
        self.trams.iter()
    }

    /// Adds a tram, which drives itself from now on.
    pub fn add_tram(&mut self, tram: Tram) {
        self.trams.push(tram);
    }

    /// Adds a worker standing on a deck.
    pub fn add_rider(&mut self, rider: Rider) {
        let id = self.people.add(rider.person.layout().build);
        self.riders.push((rider, id));
    }

    /// Adds a cab and its seated operator (its vehicle driven by the cab).
    pub fn add_cab(&mut self, cab: Cab) {
        let id = self.people.add(kn_person::body::Build::REFERENCE);
        self.cabs.push((cab, id));
    }

    /// Adds a worker at a cab's seat and wheel.
    pub fn add_driver(&mut self, driver: Driver) {
        let id = self.people.add(driver.person.layout().build);
        self.drivers.push((driver, id));
    }

    /// Adds a climber.
    pub fn add_climber(&mut self, climber: Climber) {
        let id = self.people.add(climber.person.layout().build);
        self.climbers.push((climber, id));
    }

    /// Adds a worker who pushes a truck.
    pub fn add_pusher(&mut self, pusher: Pusher) {
        let id = self.people.add(pusher.person.layout().build);
        self.pushers.push((pusher, id));
    }

    /// Those who push a truck.
    pub fn pushers(&self) -> impl Iterator<Item = &Pusher> {
        self.pushers.iter().map(|(p, _)| p)
    }

    /// Breaks the rung under every climber's hand; whether one broke.
    pub fn break_rung(&mut self) -> bool {
        self.climbers.iter_mut().fold(false, |any, (c, _)| c.break_rung() || any)
    }

    /// Has `rain` fall on worker `walker` (by the order added), as a depth of water.
    pub fn set_rain(&mut self, walker: usize, rain: kn_units::MetersPerSecond) {
        self.rained.push((walker, Wet { rain, ..Wet::DRY }));
    }

    /// Puts worker `walker` (by the order added) in `around` instead of still air at 20 °C, for their physiology.
    pub fn set_climate(&mut self, walker: usize, around: Surroundings) {
        self.climate.retain(|(w, _)| *w != walker);
        self.climate.push((walker, around));
    }

    /// Stands the seated ones' cabs in a winter gale, cold, with the heater on.
    pub fn freeze_cabs(&mut self) {
        self.heated = Some(Heated::new());
    }

    /// Adds a worker at a cab's door.
    pub fn add_doorman(&mut self, doorman: Doorman) {
        let id = self.people.add(doorman.person.layout().build);
        self.doorman = Some((doorman, id));
    }

    /// That worker.
    #[must_use]
    pub fn doorman(&self) -> Option<&Doorman> {
        self.doorman.as_ref().map(|(d, _)| d)
    }

    /// Has every cab's operator take their belt off at the next step, or put it on.
    pub fn unbuckle(&mut self) {
        self.unbuckles = true;
    }

    /// Locks their door, or unlocks it.
    pub fn lock(&mut self) {
        if let Some((d, _)) = &mut self.doorman {
            d.lock();
        }
    }

    /// Adds the workers who take hold of live machines.
    pub fn add_live(&mut self, live: Live) {
        self.live = Some(live);
    }

    /// Those workers.
    #[must_use]
    pub const fn live(&self) -> Option<&Live> {
        self.live.as_ref()
    }

    /// Adds a worker on a slope too steep to walk.
    pub fn add_sloper(&mut self, sloper: Sloper) {
        let id = self.people.add(sloper.person.layout().build);
        self.slopers.push((sloper, id));
    }

    /// Those workers.
    pub fn slopers(&self) -> impl Iterator<Item = &Sloper> {
        self.slopers.iter().map(|(s, _)| s)
    }

    /// Adds those who run, jump and crouch.
    pub fn add_athletes(&mut self, athletes: Athletes) {
        self.athletes = Some(athletes);
    }

    /// Those who run, jump and crouch.
    #[must_use]
    pub const fn athletes(&self) -> Option<&Athletes> {
        self.athletes.as_ref()
    }

    /// Adds the workers with tools in their hands.
    pub fn add_tools(&mut self, tools: Tools) {
        self.tools = Some(tools);
    }

    /// Adds the workers who reach over drive shafts.
    pub fn add_shafts(&mut self, shafts: Shafts) {
        self.shafts = Some(shafts);
    }

    /// Those workers.
    #[must_use]
    pub const fn tools(&self) -> Option<&Tools> {
        self.tools.as_ref()
    }

    /// Those workers, to be told something.
    pub const fn tools_mut(&mut self) -> Option<&mut Tools> {
        self.tools.as_mut()
    }

    /// The workers at drive shafts.
    #[must_use]
    pub const fn shafts(&self) -> Option<&Shafts> {
        self.shafts.as_ref()
    }

    /// Switches the live machines' supply off, and the drive shafts' tractors.
    pub fn switch_off(&mut self) {
        if let Some(live) = &mut self.live {
            live.switch_off();
        }
        if let Some(shafts) = &mut self.shafts {
            shafts.switch_off();
        }
    }

    /// The breath on the inside of the heated cab's glass, g/m², and the share of the view that is clear of it.
    #[must_use]
    pub fn cab_mist(&self) -> Option<(f64, f64)> {
        self.heated.as_ref().map(Heated::mist)
    }

    /// What the seated ones sit in, where their cab has a climate of its own.
    #[must_use]
    pub fn cab_air(&self) -> Option<Surroundings> {
        self.heated.as_ref().map(Heated::around)
    }

    /// Turns the wind blower to its next speed.
    pub fn blow(&mut self) {
        self.gale.turn();
    }

    /// Has P2's storm blow over the decks from now on.
    pub const fn storm(&mut self) {
        self.storm = true;
    }

    /// The wind blower.
    #[must_use]
    pub const fn gale(&self) -> &super::Gale {
        &self.gale
    }

    /// Pushes worker `walker`'s pelvis with `impulse` (N·s, world) over the next step (PER-02's push).
    pub fn push(&mut self, walker: usize, impulse: DVec3) {
        self.push = Some((walker, impulse));
    }

    /// A 30 kA stroke of lightning goes into moist ground 12 m from worker `walker`: enough to drop their legs.
    pub fn strike(&mut self, walker: usize) {
        let shock = Shock::step(&Stroke { peak: Amps::new(30e3), positive: false }, Earth::Moist, Meters::new(12.0));
        if let Some((w, _)) = self.walkers.get_mut(walker) {
            w.person.shocked(&shock);
        }
    }

    /// Lets a 5 kg block come down on worker `walker`'s head at 7 m/s over the next step, from 2.5 m over it.
    pub fn drop_on(&mut self, walker: usize) {
        self.block = Some(walker);
    }

    /// Knocks worker `walker` down and sets 300 kg on their chest, or takes the load off again.
    pub fn pin(&mut self, walker: usize) {
        self.pinning = Some(walker);
    }

    /// Does what [`Self::pin`] asked for, and sets the load down once its worker lies.
    fn press(&mut self, world: &mut World) {
        if let Some(i) = self.pinning.take() {
            let who = self.walkers.get_mut(i).map(|w| &mut w.0);
            match (self.pinned.take(), who) {
                (Some(on), who) => on.free(world, who),
                (None, Some(who)) => self.pinned = Some(Pinned::new(i, who)),
                (None, None) => {}
            }
        }
        if let Some(on) = &mut self.pinned
            && let Some((w, _)) = self.walkers.get_mut(on.walker)
        {
            on.step(world, w);
        }
    }

    /// Puts the block asked for in `world`, over its worker's head.
    fn let_go(&mut self, world: &mut World) {
        let Some((w, _)) = self.block.take().and_then(|i| self.walkers.get(i)) else { return };
        let Some(head) = w.person.body(Segment::HeadNeck).and_then(|h| world.pose(h)) else { return };
        let block = Shape::cuboid(DVec3::new(0.2, 0.1, 0.1));
        let at = Pose::at(head.position + DVec3::Y * 0.4);
        let desc = BodyDesc { velocity: DVec3::Y * -7.0, ..BodyDesc::dynamic(block, Material::CONCRETE, at) };
        let _ = world.add_body(&desc);
    }

    /// Asks every driver's wheel to turn by `by` rad.
    pub fn steer(&mut self, by: f64) {
        for (d, _) in &mut self.drivers {
            d.steer += by;
        }
    }

    /// The drivers.
    pub fn drivers(&self) -> impl Iterator<Item = &Driver> {
        self.drivers.iter().map(|(d, _)| d)
    }

    /// The climbers.
    pub fn climbers(&self) -> impl Iterator<Item = &Climber> {
        self.climbers.iter().map(|(c, _)| c)
    }

    /// The first full body on the site, for the first-person camera: a worker, a rider, a driver or a climber, or a
    /// crowd person in a full body.
    #[must_use]
    pub fn first_person(&self) -> Option<&kn_couple_person::Person> {
        self.walkers
            .first()
            .map(|(w, _)| &w.person)
            .or_else(|| self.riders.first().map(|(r, _)| &r.person))
            .or_else(|| self.drivers.first().map(|(d, _)| &d.person))
            .or_else(|| self.climbers.first().map(|(c, _)| &c.person))
            .or_else(|| {
                self.near.people().find_map(|e| match &e.body {
                    kn_couple_person::lod::Body::Full(p) => Some(p.as_ref()),
                    kn_couple_person::lod::Body::Reduced(_) => None,
                })
            })
    }

    /// The riders.
    pub fn riders(&self) -> impl Iterator<Item = &Rider> {
        self.riders.iter().map(|(r, _)| r)
    }

    /// The cabs.
    pub fn cabs(&self) -> impl Iterator<Item = &Cab> {
        self.cabs.iter().map(|(c, _)| c)
    }

    /// The workers.
    pub fn walkers(&self) -> impl Iterator<Item = &Walker> {
        self.walkers.iter().map(|(w, _)| w)
    }

    /// The person world: the physiology and the crowd.
    #[must_use]
    pub fn people(&self) -> &PersonWorld {
        &self.people
    }

    /// Steps taken.
    #[must_use]
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// Before the world's 240 Hz step: every controller sets its person's, deck's or cab's drives.
    pub fn before(&mut self, world: &mut World) {
        let t = crate::time_of(self.steps, crate::DT_COUPLED);
        for d in &self.decks {
            d.drive(world, t);
        }
        let unbuckles = core::mem::take(&mut self.unbuckles);
        for tram in &self.trams {
            tram.drive(world, t);
        }
        for (c, _) in &mut self.cabs {
            if unbuckles {
                c.unbuckle(world);
            }
            c.control(world, t, self.steps);
        }
        let walking = self.walkers.iter_mut().map(|(w, _)| &mut w.person);
        self.gale.drive(world, walking.chain(self.riders.iter_mut().map(|(r, _)| &mut r.person)));
        if self.storm {
            super::gale::storm(world, self.riders.iter_mut().map(|(r, _)| r), t);
        }
        for (w, _) in &mut self.walkers {
            w.press_down(world);
        }
        // Everyone looks at the world side by side, then each sets their own drives, in order: the same as one after another,
        // since no one's drives are anything another looks at (decisions §1369).
        let postures: Vec<Posture> =
            self.walkers.par_iter_mut().with_min_len(ASIDE).map(|(w, _)| w.look(world)).collect();
        for ((w, _), posture) in self.walkers.iter_mut().zip(&postures) {
            w.act(world, posture);
        }
        let postures: Vec<Posture> =
            self.riders.par_iter_mut().with_min_len(ASIDE).map(|(r, _)| r.look(world)).collect();
        for ((r, _), posture) in self.riders.iter_mut().zip(postures) {
            r.act(world, posture);
        }
        for (d, _) in &mut self.drivers {
            d.control(world);
        }
        for (c, _) in &mut self.climbers {
            c.control(world);
        }
        if let Some((d, _)) = &mut self.doorman {
            d.control(world);
        }
        for (p, _) in &mut self.pushers {
            p.control(world);
        }
        self.let_go(world);
        self.press(world);
        if let Some(live) = &mut self.live {
            live.control(world);
        }
        for (s, _) in &mut self.slopers {
            s.control(world);
        }
        if let Some(tools) = &mut self.tools {
            tools.control(world);
        }
        if let Some(shafts) = &mut self.shafts {
            shafts.control(world);
        }
        if let Some(athletes) = &mut self.athletes {
            athletes.control(world);
        }
        if let Some((i, impulse)) = self.push.take()
            && let Some((w, _)) = self.walkers.get(i)
            && let Some(pelvis) = w.person.body(kn_person::body::Segment::Pelvis)
            && let Some(at) = world.pose(pelvis).map(|p| p.position)
        {
            let dt = world.settings().step.value();
            world.apply_force(pelvis, impulse / dt, at);
        }
        self.near.control(world, &level);
    }

    /// After the world's step: the tasks move on and the person world counts the step (the crowd at 30 Hz, physiology
    /// at 1 Hz). The crowd's share of its time, ms.
    pub fn after(&mut self, world: &mut World) -> f64 {
        // A replacement the world refuses leaves the worker where they lie.
        for (w, _) in &mut self.walkers {
            let _ = w.advance(world);
        }
        for (r, _) in &mut self.riders {
            let _ = r.advance(world);
        }
        for (p, _) in &mut self.pushers {
            let _ = p.advance(world);
        }
        for (c, id) in &mut self.cabs {
            let a = c.seat_acceleration(world);
            let seat = kn_person::physio::vibration::SeatAcceleration {
                fore_aft: kn_units::MetersPerSecondSquared::new(a.x),
                lateral: kn_units::MetersPerSecondSquared::new(a.z),
                vertical: kn_units::MetersPerSecondSquared::new(a.y),
            };
            self.people.sample_seat(*id, seat);
        }
        self.steps += 1;
        if self.steps.is_multiple_of(SECOND) {
            self.expose(world);
        }
        let crowd = Instant::now();
        // The bodies report to the crowd before its tick, which comes on every eighth step.
        if (self.people.step_index() + 1).is_multiple_of(8) {
            let crowd = self.people.crowd_mut();
            self.near.report(world, &level, crowd);
            if !self.trams.is_empty() {
                crowd.set_vehicles(self.trams.iter().filter_map(|t| t.seen(world)));
                self.near.steer(crowd, &level);
            }
        }
        self.changes.clear();
        let observer = self.observer.at(crate::time_of(self.steps, crate::DT_COUPLED));
        self.people.step(observer, &level, &mut self.changes);
        self.changed += self.changes.len();
        // A body the world refuses leaves that person without one until their next change.
        let _ = self.near.apply(world, &self.changes, &level, crowd_group);
        ms(crowd.elapsed())
    }

    /// What each worker did over the last second, for their physiology.
    fn expose(&mut self, world: &World) {
        let air = Kelvin::STANDARD_AMBIENT;
        for (i, (w, id)) in self.walkers.iter().enumerate() {
            let around =
                self.climate.iter().find(|(k, _)| *k == i).map_or_else(|| Surroundings::still_air(air), |(_, a)| *a);
            let blows = self.gale.blows().0;
            let around =
                Surroundings { air_speed: MetersPerSecond::new(around.air_speed.value().max(blows.value())), ..around };
            let speed = w.speed();
            let surface = match w.lane.kind {
                LaneKind::Mud => Surface::Bog,
                LaneKind::Snow => Surface::Snow { depth: w.sinkage() },
                _ => Surface::Paved,
            };
            let grade = match w.lane.kind {
                LaneKind::Ramp(deg) => kn_math::det::tan(deg.to_radians()),
                _ => 0.0,
            };
            let load = if w.lane.kind == LaneKind::Carrying { w.load.value() } else { 0.0 };
            let activity = if speed > 0.0 {
                Activity { surface, grade, load: Kilograms::new(load), ..Activity::moving(MetersPerSecond::new(speed)) }
            } else {
                Activity::STANDING
            };
            self.people.expose(*id, activity, around);
            let rain = self.rained.iter().find(|(k, _)| *k == i).map_or(Wet::DRY, |(_, w)| *w);
            self.people.wet(*id, Wet { under: w.person.soaked(world), water: MELTWATER, ..rain });
        }
        let standing = self.riders.iter().map(|(_, id)| *id).chain(self.climbers.iter().map(|(_, id)| *id));
        let standing = standing.chain(self.doorman.iter().map(|(_, id)| *id));
        let standing = standing.chain(self.pushers.iter().map(|(_, id)| *id));
        let standing = standing.chain(self.slopers.iter().map(|(_, id)| *id));
        let seated = self.cabs.iter().map(|(_, id)| *id).chain(self.drivers.iter().map(|(_, id)| *id));
        let still = Surroundings::still_air(air);
        if let Some(cab) = &mut self.heated {
            cab.second();
        }
        let within = self.heated.as_ref().map_or(still, Heated::around);
        let all: Vec<_> = standing
            .map(|id| (id, Activity::STANDING, still))
            .chain(seated.map(|id| (id, Activity::SEATED, within)))
            .collect();
        for (id, activity, around) in all {
            self.people.expose(id, activity, around);
        }
    }

    /// What has happened so far.
    #[must_use]
    pub fn tally(&self) -> Tally {
        let (mut laps, mut falls) = (0, 0);
        for w in self.walkers() {
            laps += w.laps;
            falls += w.falls;
        }
        falls += self.riders().map(|r| r.falls).sum::<u32>();
        let [full, reduced] = self.near.counts();
        Tally {
            laps,
            falls,
            full: self.walkers.len() + self.riders.len() + full,
            reduced,
            seated: self.cabs.len(),
            changes: self.changed,
            crowd: self.people.crowd().counts(),
        }
    }

    /// Each lane kind's workers walking, standing and down, as a line of text.
    #[must_use]
    pub fn status_in(&self, world: &World) -> String {
        let mut out = String::new();
        let riding = self.riders().filter(|r| !r.is_down()).count();
        if !self.riders.is_empty() {
            out.push_str(&format!("riders: {riding} of {} up; ", self.riders.len()));
        }
        if !self.cabs.is_empty() {
            let (mut belt, mut slide, mut arms) = (0.0_f64, 0.0_f64, 0);
            for c in self.cabs() {
                belt = belt.max(-c.belt_forces(world).iter().sum::<f64>());
                slide = slide.max(c.slide(world).abs());
                arms += c.hands.iter().filter(|h| **h).count();
            }
            out.push_str(&format!("cabs: belts to {belt:.0} N, slid to {:.0} mm, {arms} hands on rims; ", 1e3 * slide));
        }
        if !self.people.crowd().is_empty() {
            let [f, r, k, st] = self.people.crowd().counts();
            let seam = self.near.seam();
            out.push_str(&format!(
                "crowd: {f} full, {r} reduced, {k} kinematic, {st} statistical; seam {} crossings ({} body to body), \
                 worst {:.1e} m, {:.1e} m/s, {:.1e} of a cycle; ",
                seam.crossings, seam.between, seam.position, seam.velocity, seam.phase
            ));
        }
        let mut kinds: Vec<String> = Vec::new();
        for w in self.walkers() {
            let name = format!("{:?}", w.lane.kind);
            if !kinds.contains(&name) {
                kinds.push(name);
            }
        }
        for name in kinds {
            let (mut walking, mut down, mut laps) = (0, 0, 0);
            for w in self.walkers().filter(|w| format!("{:?}", w.lane.kind) == name) {
                walking += usize::from(w.is_walking());
                down += usize::from(w.is_down());
                laps += w.laps;
            }
            let sinks =
                self.walkers().find(|w| format!("{:?}", w.lane.kind) == name).map_or(0.0, |w| w.sinkage().value());
            let sinks = if sinks > 0.0 { format!(", boots {:.0} mm deep", 1e3 * sinks) } else { String::new() };
            out.push_str(&format!("{name}: {walking} walking, {down} down, {laps} laps{sinks}; "));
        }
        out
    }

    /// Adds the person world's state (physiology and crowd), the workers' laps and falls and the crowd's seam to a
    /// hash.
    pub fn mix(&self, h: &mut Hasher) {
        h.u64(self.people.hash());
        for w in self.walkers() {
            h.u64(u64::from(w.laps));
            h.u64(u64::from(w.falls));
        }
        for r in self.riders() {
            h.u64(u64::from(r.falls));
        }
        let seam = self.near.seam();
        h.u64(u64::from(seam.crossings));
        h.f64(seam.position);
        h.f64(seam.velocity);
        h.f64(seam.phase);
    }
}

impl Default for Party {
    fn default() -> Self {
        Self::new()
    }
}

impl core::ops::Deref for Site {
    type Target = Party;

    fn deref(&self) -> &Party {
        &self.party
    }
}

impl core::ops::DerefMut for Site {
    fn deref_mut(&mut self) -> &mut Party {
        &mut self.party
    }
}

impl Site {
    /// An empty site: a world of default settings and no crowd.
    #[must_use]
    pub fn new() -> Self {
        Self { world: World::new(kn_physics::Settings::default()), party: Party::new() }
    }

    /// The world, to build in.
    pub fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    /// The world.
    #[must_use]
    pub fn world(&self) -> &World {
        &self.world
    }

    /// One 240 Hz step, its parts' times added to `split`, ms.
    pub fn step(&mut self, split: &mut SiteSplit) {
        let start = Instant::now();
        self.party.before(&mut self.world);
        split.control += ms(start.elapsed());
        let solving = Instant::now();
        self.world.step();
        split.physics += ms(solving.elapsed());
        let after = Instant::now();
        let crowd = self.party.after(&mut self.world);
        split.control += ms(after.elapsed()) - crowd;
        split.crowd += crowd;
    }

    /// One 60 fps frame: [`STEPS_PER_FRAME`] steps.
    pub fn frame(&mut self) -> SiteSplit {
        let mut split = SiteSplit::default();
        for _ in 0..STEPS_PER_FRAME {
            self.step(&mut split);
        }
        split
    }

    /// Each lane kind's workers walking, standing and down, as a line of text.
    #[must_use]
    pub fn status(&self) -> String {
        self.party.status_in(&self.world)
    }

    /// The scene's hash: every body's state and everything the world carries, and the people's ([`Party::mix`]).
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        self.party.mix(&mut h);
        h.finish()
    }

    /// Whether every body's pose is finite.
    #[must_use]
    pub fn finite(&self) -> bool {
        self.world.bodies().all(|b| self.world.pose(b).is_none_or(|p| p.position.is_finite()))
    }
}

impl Default for Site {
    fn default() -> Self {
        Self::new()
    }
}

/// A duration in ms.
fn ms(d: std::time::Duration) -> f64 {
    d.as_secs_f64() * 1e3
}
