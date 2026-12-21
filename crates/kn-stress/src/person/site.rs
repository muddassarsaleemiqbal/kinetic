//! A person scene's world: the bodies in one `kn-physics` world, the people's physiology and the crowd in a
//! `kn-person` world, and each worker's task, stepped at 240 Hz in the design's order (`person.md` §6.6): the
//! controllers set the drives, the world steps, the tasks move on, and the person world counts the step (the crowd
//! at 30 Hz, physiology at 1 Hz).

use std::time::Instant;

use kn_math::DVec3;
use kn_person::crowd::{Crowd, LodPolicy, Transition};
use kn_person::physio::Activity;
use kn_person::physio::metabolic::Surface;
use kn_person::physio::thermal::Surroundings;
use kn_person::{PersonId, PersonWorld};
use kn_physics::World;
use kn_units::{Kelvin, Kilograms, MetersPerSecond};

use super::cab::Cab;
use super::deck::{Deck, Rider};
use super::lane::LaneKind;
use super::walker::{CRATE, Walker};
use crate::Hasher;

/// The steps in a 60 fps frame: four of 240 Hz.
pub const STEPS_PER_FRAME: u32 = 4;
/// Steps in a second.
const SECOND: u64 = 240;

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
    /// Seated operators (the reduced seated body).
    pub seated: usize,
    /// The crowd's level changes.
    pub changes: usize,
}

/// A person scene.
#[expect(missing_debug_implementations, reason = "the world has no `Debug`")]
pub struct Site {
    world: World,
    people: PersonWorld,
    walkers: Vec<(Walker, PersonId)>,
    decks: Vec<Deck>,
    riders: Vec<(Rider, PersonId)>,
    cabs: Vec<(Cab, PersonId)>,
    changes: Vec<Transition>,
    changed: usize,
    steps: u64,
}

/// The ground for the crowd and the observer, where nothing else gives it: level.
fn level(_: f64, _: f64) -> f64 {
    0.0
}

impl Site {
    /// An empty site: a world of default settings and no crowd.
    #[must_use]
    pub fn new() -> Self {
        let crowd = Crowd::new(Vec::new(), &[], LodPolicy::DESIGN);
        Self {
            world: World::new(kn_physics::Settings::default()),
            people: PersonWorld::new(crowd),
            walkers: Vec::new(),
            decks: Vec::new(),
            riders: Vec::new(),
            cabs: Vec::new(),
            changes: Vec::new(),
            changed: 0,
            steps: 0,
        }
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

    /// Adds a worker.
    pub fn add_walker(&mut self, walker: Walker) {
        let id = self.people.add(walker.person.layout().build);
        self.walkers.push((walker, id));
    }

    /// Adds a moving deck, driven by its motion from now on.
    pub fn add_deck(&mut self, deck: Deck) {
        self.decks.push(deck);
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

    /// One 240 Hz step, its parts' times added to `split`, ms.
    pub fn step(&mut self, split: &mut SiteSplit) {
        let t = crate::time_of(self.steps, crate::DT_COUPLED);
        let t0 = Instant::now();
        for d in &self.decks {
            d.drive(&mut self.world, t);
        }
        for (c, _) in &mut self.cabs {
            c.control(&mut self.world, t, self.steps);
        }
        for (w, _) in &mut self.walkers {
            w.control(&mut self.world);
        }
        for (r, _) in &mut self.riders {
            r.control(&mut self.world);
        }
        let t1 = Instant::now();
        self.world.step();
        let t2 = Instant::now();
        // A replacement the world refuses leaves the worker where they lie.
        for (w, _) in &mut self.walkers {
            let _ = w.advance(&mut self.world);
        }
        for (r, _) in &mut self.riders {
            let _ = r.advance(&mut self.world);
        }
        for (c, id) in &mut self.cabs {
            let a = c.seat_acceleration(&self.world);
            let seat = kn_person::physio::vibration::SeatAcceleration {
                fore_aft: kn_units::MetersPerSecondSquared::new(a.x),
                lateral: kn_units::MetersPerSecondSquared::new(a.z),
                vertical: kn_units::MetersPerSecondSquared::new(a.y),
            };
            self.people.sample_seat(*id, seat);
        }
        self.steps += 1;
        if self.steps.is_multiple_of(SECOND) {
            self.expose();
        }
        let t3 = Instant::now();
        self.changes.clear();
        self.people.step(DVec3::ZERO, &level, &mut self.changes);
        self.changed += self.changes.len();
        let t4 = Instant::now();
        split.control += ms(t1 - t0) + ms(t3 - t2);
        split.physics += ms(t2 - t1);
        split.crowd += ms(t4 - t3);
    }

    /// One 60 fps frame: [`STEPS_PER_FRAME`] steps.
    pub fn frame(&mut self) -> SiteSplit {
        let mut split = SiteSplit::default();
        for _ in 0..STEPS_PER_FRAME {
            self.step(&mut split);
        }
        split
    }

    /// What each worker did over the last second, for their physiology.
    fn expose(&mut self) {
        let air = Kelvin::STANDARD_AMBIENT;
        for (w, id) in &self.walkers {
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
            let load = if w.lane.kind == LaneKind::Carrying { CRATE } else { 0.0 };
            let activity = if speed > 0.0 {
                Activity { surface, grade, load: Kilograms::new(load), ..Activity::moving(MetersPerSecond::new(speed)) }
            } else {
                Activity::STANDING
            };
            self.people.expose(*id, activity, Surroundings::still_air(air), air);
        }
        for (_, id) in &self.riders {
            self.people.expose(*id, Activity::STANDING, Surroundings::still_air(air), air);
        }
        for (_, id) in &self.cabs {
            self.people.expose(*id, Activity::SEATED, Surroundings::still_air(air), air);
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
        Tally {
            laps,
            falls,
            full: self.walkers.len() + self.riders.len(),
            seated: self.cabs.len(),
            changes: self.changed,
        }
    }

    /// Each lane kind's workers walking, standing and down, as a line of text.
    #[must_use]
    pub fn status(&self) -> String {
        let mut out = String::new();
        let riding = self.riders().filter(|r| !r.is_down()).count();
        if !self.riders.is_empty() {
            out.push_str(&format!("riders: {riding} of {} up; ", self.riders.len()));
        }
        if !self.cabs.is_empty() {
            let (mut belt, mut slide, mut arms) = (0.0_f64, 0.0_f64, 0);
            for c in self.cabs() {
                belt = belt.max(-c.belt_forces(&self.world).iter().sum::<f64>());
                slide = slide.max(c.slide(&self.world).abs());
                arms += c.arms.iter().flatten().count();
            }
            out.push_str(&format!("cabs: belts to {belt:.0} N, slid to {:.0} mm, {arms} hands on rims; ", 1e3 * slide));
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
            let drag = self.walkers().find(|w| format!("{:?}", w.lane.kind) == name).map_or(0.0, Walker::drag);
            out.push_str(&format!("{name}: {walking} walking, {down} down, {laps} laps, drag {drag:.0} N; "));
        }
        out
    }

    /// The scene's hash: every body's state and everything the world carries, the person world's (physiology and
    /// crowd), and the workers' laps and falls.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        h.u64(self.people.hash());
        for w in self.walkers() {
            h.u64(u64::from(w.laps));
            h.u64(u64::from(w.falls));
        }
        for r in self.riders() {
            h.u64(u64::from(r.falls));
        }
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
