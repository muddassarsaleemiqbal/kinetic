//! **L3, a construction site of fifty working machines** (`docs/design/lod.md` §5.1) on 500 by 500 m of a quarry: ten
//! all-terrain cranes lifting slung loads ([`cranes`]), ten excavators, five dozers and five loaders working the ground
//! and fifteen articulated haulers on their road ([`ground`]), and five gensets in parallel carrying the site's load. A
//! foreman walks the site and puts a gauge on one machine after another ([`patrol`]).
//!
//! The level-of-detail manager ranks all fifty from where the foreman is 60 times a second, and a gauge on a machine
//! pins it at full detail, as do his own reach, a camera set down to film it, the flow view on it, a roll-over, and what comes within a guard's width of any of those
//! ([`kn_lod_manager::pins()`]); the sets, which share a bus, go together. Folding held joints changes no answer, so it goes on at every tier (`lod.md` §2): the
//! functions of a crane that stand still are locked (`kn_lod_mech::Locker`, `lod-mechanical.md` §4), the outriggers of
//! one that works, and of one parked on its brakes the slew, the winches and the boom with them. A crane with a gauge on
//! it has every joint live while it is read. No machine here has a reduced model of its own yet, so all are stepped in
//! full whatever tier the manager holds them at; [`YardReading::held`] says what it asks for.
//!
//! Each crane stands on its own piece of floor, out of the others' reach, in a machine solver of its own
//! (`kn-implicit`); everything on the soil shares one world with the terrain. The cranes, the ground and the sets step
//! side by side on the thread pool.

mod bench;
mod cranes;
mod drawn;
mod ground;
mod keep;
mod locks;
mod patrol;

pub use bench::{YardMeasure, measure};
pub use drawn::{Lies, Stands, YardPart};

use std::time::Instant;

use rayon::prelude::*;

use kn_lod_core::{PinMask, SIM_BUDGET_WU, SimEntityId, SimLod, TierCosts, WorkUnits};
use kn_lod_manager::{Feed, Inputs, Manager, Seen, Thing, Watch, pins};
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_terrain::Weather;
use kn_units::Seconds;

use self::cranes::Crane;
use self::ground::Ground;
use self::patrol::{Gauged, Patrol};
use crate::lod::{millimetres, whole};
use crate::machines::farm::{Farm, Sharing};
use crate::terrain::Works;
use crate::{DT_COUPLED, Hasher, time_of};

/// Steps between the manager's evaluations: 60 Hz.
const EVERY: u64 = 4;
/// How often the sets' load moves by a tenth, steps, and the tenths it goes through: the site's pumps, lights and
/// compressors coming and going.
const BLOCK: u64 = 5 * 240;
const LOADS: [f64; 6] = [0.4, 0.5, 0.7, 0.6, 0.8, 0.5];
/// Where the sets stand, m.
const SETS: DVec3 = DVec3::new(30.0, 0.0, 470.0);
/// A working machine's cost a frame at each tier, work units of a quarter microsecond (`lod.md` §2's 1.4 to 2.6 ms at
/// full detail, 0.75 to 0.9 of it reduced and 0.025 to 0.1 lumped), a set's (its engine, alternator and share of the
/// bus), and one change's: locking a machine's functions or letting them go.
const MACHINE: [u64; 5] = [8_000, 6_400, 500, 1, 0];
const SET: [u64; 5] = [800, 600, 100, 1, 0];
const CHANGE: u64 = 600;

/// How many of each machine a site has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct YardSize {
    /// Cranes.
    pub cranes: u32,
    /// Excavators.
    pub excavators: u32,
    /// Dozers.
    pub dozers: u32,
    /// Loaders.
    pub loaders: u32,
    /// Haulers.
    pub haulers: u32,
    /// Gensets.
    pub sets: u32,
}

impl YardSize {
    /// The design's fifty, `k` times over.
    #[must_use]
    pub const fn site(k: u32) -> Self {
        Self { cranes: 10 * k, excavators: 10 * k, dozers: 5 * k, loaders: 5 * k, haulers: 15 * k, sets: 5 * k }
    }

    /// One of each and a second crane and set: a test's.
    pub const SMALL: Self = Self { cranes: 2, excavators: 1, dozers: 1, loaders: 1, haulers: 1, sets: 2 };

    /// All its machines.
    #[must_use]
    pub const fn machines(self) -> u32 {
        self.cranes + self.excavators + self.dozers + self.loaders + self.haulers + self.sets
    }
}

/// What a site's last step took and how it stands.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct YardReading {
    /// The manager's and the locks' share of the last step, and the whole step, ms.
    pub lod: f64,
    /// See `lod`.
    pub total: f64,
    /// How many machines the manager holds at each tier, finest first, and its changes so far.
    pub held: [usize; 5],
    /// See `held`.
    pub changes: u64,
    /// How many machines each reason holds at full detail, in [`PinMask`]'s order.
    pub pins: [usize; 8],
    /// Of the cranes' joints, how many are locked, and how many there are.
    pub locked: (usize, usize),
    /// The share of its life that the most tired of the cranes' boom feet has had.
    pub worn: f64,
    /// The machine the foreman's gauge is on and what it reads: a crane's lift cylinder's pressure, Pa, or a set's
    /// frequency, Hz.
    pub gauge: Option<(u32, f64)>,
    /// The gauges put on so far.
    pub attached: u32,
}

/// The site.
pub struct Yard {
    cranes: Vec<Crane>,
    world: World,
    works: Works,
    /// The ground's machines' main bodies, in the order of their numbers.
    bodies: Vec<BodyId>,
    farm: Farm,
    size: YardSize,
    manager: Manager,
    patrol: Patrol,
    /// Where a player of another scene looks at the site from, on its own axes: they stand in for the foreman.
    eye: Option<DVec3>,
    /// A camera set down on the site and a point on its axis, and the flow view's middle and radius, m.
    film: Option<[DVec3; 2]>,
    flow: Option<(DVec3, f64)>,
    pinned: [usize; 8],
    /// Whether every machine on the ground goes at every tick, wherever the player is ([`Yard::in_full`]).
    full: bool,
    /// The work units of what is held.
    cost: WorkUnits,
    changes: u64,
    steps: u64,
    reading: YardReading,
}

impl Yard {
    /// The site of `size`, everything on it at work from its start. `None` where a part of it cannot be built.
    #[must_use]
    pub fn new(size: YardSize) -> Option<Self> {
        let cranes = (0..size.cranes).map(Crane::new).collect::<Option<Vec<_>>>()?;
        let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), ..Settings::default() });
        let Ground { terrain, placed, machines, bodies, parts } = Ground::new(&mut world, size)?;
        // Each machine on the soil by itself (docs/decisions.md §1460).
        world.set_machine_solver(true);
        let works = Works::new(terrain, Weather::default(), machines).with_placed(placed).paced(parts);
        let mut farm = Farm::fleet(usize::try_from(size.sets).ok()?)?;
        farm.set_sharing(Sharing::Line);
        let mut manager = Manager::new(SIM_BUDGET_WU);
        let driven = u64::from(size.machines() - size.sets);
        for id in 0..u64::from(size.machines()) {
            let costs = TierCosts(if id < driven { MACHINE } else { SET }.map(WorkUnits));
            manager.add(SimEntityId(id), (costs, WorkUnits(CHANGE)), SimLod::Reduced);
        }
        let patrol = Patrol::new(size);
        let reading = YardReading::default();
        Some(Self {
            cranes,
            world,
            works,
            bodies,
            farm,
            size,
            manager,
            patrol,
            eye: None,
            film: None,
            flow: None,
            pinned: [0; 8],
            full: false,
            cost: WorkUnits(0),
            changes: 0,
            steps: 0,
            reading,
        })
    }

    /// One 240 Hz step, on every thread there is ([`kn_physics::wide`]).
    pub fn step(&mut self) {
        kn_physics::wide(|| self.tick());
    }

    fn tick(&mut self) {
        let start = Instant::now();
        let mut lod = 0.0;
        if self.steps.is_multiple_of(EVERY) {
            self.rank();
            lod = start.elapsed().as_secs_f64();
        }
        let steps = self.steps;
        if steps.is_multiple_of(BLOCK) {
            let n = usize::try_from(steps / BLOCK).unwrap_or(0) % LOADS.len();
            self.farm.set_load(LOADS.get(n).copied().unwrap_or(0.5));
        }
        // The cranes, the ground and the sets touch nothing of one another's.
        let Self { cranes, world, works, farm, .. } = self;
        let ground = || {
            works.before(world);
            world.step();
            let _ = works.after(world);
        };
        let apart = || cranes.par_iter_mut().map(|c| c.step(steps)).sum::<f64>();
        let ((), (looks, ())) = rayon::join(ground, || rayon::join(apart, || farm.step()));
        self.steps += 1;
        self.read((lod + looks) * 1e3, start.elapsed().as_secs_f64() * 1e3);
    }

    /// Has another scene's player look at it from `eye`, on its own axes, in its foreman's place, with `budget` to spend
    /// from its next evaluation on.
    pub(super) const fn lead(&mut self, eye: DVec3, budget: WorkUnits) {
        self.eye = Some(eye);
        self.manager.set_budget(budget);
    }

    /// The same site, its machines on the ground stepped at every tick however far off and its cranes at their working pace while parked:
    /// what the slower paces are held against.
    #[must_use]
    pub fn in_full(mut self) -> Self {
        self.cranes.iter_mut().for_each(|c| c.keeps_pace = true);
        Self { full: true, ..self }
    }

    /// Sets a camera down on it, at the first of `film` and looking at the second, or takes it away.
    pub const fn film(&mut self, film: Option<[DVec3; 2]>) {
        self.film = film;
    }

    /// Whether a camera stands on it.
    #[must_use]
    pub const fn filmed(&self) -> bool {
        self.film.is_some()
    }

    /// Turns the flow view on the air within the second of `flow` of the first, m, or off.
    pub const fn show_flow(&mut self, flow: Option<(DVec3, f64)>) {
        self.flow = flow;
    }

    /// Whether the flow view is on somewhere on it.
    #[must_use]
    pub const fn flows(&self) -> bool {
        self.flow.is_some()
    }

    /// The work units its machines are held at.
    pub(super) const fn cost(&self) -> WorkUnits {
        self.cost
    }

    /// The manager's evaluation: where every machine is, what the gauge pins, and each crane told whether it is on it.
    fn rank(&mut self) {
        let foreman = self.eye.unwrap_or_else(|| self.patrol.walk(self.steps));
        let gauge = self.patrol.gauge().filter(|_| self.eye.is_none());
        let mut inputs = Vec::with_capacity(self.bodies.len() + self.cranes.len());
        let anchor = millimetres(foreman);
        let mut things = Vec::with_capacity(inputs.capacity());
        let mut add = |id: u32, (at, velocity): (DVec3, DVec3), radius: u64, (working, fault): (bool, bool)| {
            let closing = whole(velocity.dot((foreman - at).normalize_or_zero()));
            let seen = Seen { position: millimetres(at), radius, closing, in_frustum: true, working };
            let given = if gauge == Some(id) { PinMask::INSTRUMENT_ATTACHED } else { PinMask::NONE };
            let id = SimEntityId(u64::from(id));
            let speed = whole(velocity.length()).unsigned_abs();
            things.push(Thing { id, at: seen.position, radius, speed, fault, given });
            inputs.push((id, Inputs { seen, pins: given, route: false, asleep: false }));
        };
        for (id, c) in (0u32..).zip(&self.cranes) {
            add(id, (cranes::place(id), DVec3::ZERO), 14_000, (c.works(), false));
        }
        for (id, &body) in (self.size.cranes..).zip(&self.bodies) {
            let (Some(pose), Some((v, _))) = (self.world.pose(body), self.world.velocity(body)) else { continue };
            // One that lies on its side is in trouble.
            add(id, (pose.position, v), 4_000, (true, (pose.rotation * DVec3::Y).y < 0.5));
        }
        for k in 0..self.size.sets {
            let at = SETS + DVec3::X * (6.0 * f64::from(k));
            add(self.size.machines() - self.size.sets + k, (at, DVec3::ZERO), 2_000, (true, false));
        }
        let feeds: Vec<Feed> =
            self.film.iter().map(|f| Feed { at: millimetres(f[0]), aims: millimetres(f[1]), zoom: 10 }).collect();
        let watch = Watch {
            on_foot: self.eye.is_none().then_some(anchor),
            flow: self.flow.map(|(at, wide)| (millimetres(at), whole(wide).unsigned_abs())),
            feeds: &feeds,
        };
        let first = u64::from(self.size.machines() - self.size.sets);
        let bus: Vec<_> =
            (1..u64::from(self.size.sets)).map(|k| (SimEntityId(first), SimEntityId(first + k))).collect();
        let held = pins(&watch, &things, &bus);
        self.pinned = [0; 8];
        for ((_, input), pin) in inputs.iter_mut().zip(&held) {
            input.pins = *pin;
            for (k, n) in self.pinned.iter_mut().enumerate() {
                *n += usize::from(pin.0 >> k & 1);
            }
        }
        let done = self.manager.evaluate(self.steps, anchor, &inputs);
        self.cost = done.total;
        self.changes += u64::try_from(done.taken.len()).unwrap_or(0);
        // A reduced machine is the full one with its joints locked: nothing is built off the thread.
        for (id, tier) in done.prefetch {
            self.manager.prepared(id, tier);
        }
        let first = self.cranes.len();
        let whole = |k: usize| self.full || held.get(first + k).is_some_and(|p| p.any());
        self.works.seen_from(&mut self.world, foreman, whole);
        for (id, c) in (0u32..).zip(&mut self.cranes) {
            c.gauged = held.get(usize::try_from(id).unwrap_or(usize::MAX)).is_some_and(|p| p.any());
        }
    }

    /// Reads the site after its step, whose times were `lod` and `total`, ms.
    fn read(&mut self, lod: f64, total: f64) {
        let mut held = [0; 5];
        for k in self.manager.kept() {
            if let Some(n) = held.get_mut(k.tier.index()) {
                *n += 1;
            }
        }
        let locked = self.cranes.iter().map(Crane::locked).fold((0, 0), |a, b| (a.0 + b.0, a.1 + b.1));
        let gauge = self.patrol.on().and_then(|on| {
            let value = match on {
                Gauged::Crane(k) => self.cranes.get(usize::try_from(k).ok()?)?.lift_pressure(),
                Gauged::Set(_) => self.farm.reading().hertz,
            };
            Some((on.machine(self.size), value))
        });
        self.reading = YardReading {
            lod,
            total,
            held,
            changes: self.changes,
            pins: self.pinned,
            locked,
            worn: self.cranes.iter().map(Crane::worn).fold(0.0, f64::max),
            gauge,
            attached: self.patrol.attached(),
        };
    }

    /// One 60 fps frame of four steps: its level-of-detail and whole times, ms.
    pub fn frame(&mut self) -> (f64, f64) {
        let mut sum = (0.0, 0.0);
        for _ in 0..EVERY {
            self.step();
            sum.0 += self.reading.lod;
            sum.1 += self.reading.total;
        }
        sum
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> &YardReading {
        &self.reading
    }

    /// The time since the start, s.
    #[must_use]
    pub fn time(&self) -> f64 {
        time_of(self.steps, DT_COUPLED)
    }

    /// The works on the ground: the terrain and its machines.
    #[must_use]
    pub const fn works(&self) -> &Works {
        &self.works
    }

    /// Where each of the ground's machines is, in the order of their numbers.
    pub fn machines(&self) -> impl Iterator<Item = DVec3> {
        self.bodies.iter().filter_map(|&b| self.world.pose(b).map(|p| p.position))
    }

    /// The sets.
    #[must_use]
    pub const fn sets(&self) -> &Farm {
        &self.farm
    }

    /// Faults over every world, and the cranes' networks' solves that failed and that did not settle.
    #[must_use]
    pub fn faults(&self) -> (u64, u32, u32) {
        let nets = self.cranes.iter().map(Crane::solve_faults).fold((0, 0), |a, b| (a.0 + b.0, a.1 + b.1));
        (self.world.faults() + self.cranes.iter().map(Crane::faults).sum::<u64>(), nets.0, nets.1)
    }

    /// The site's state hash.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        for c in &self.cranes {
            c.mix(&mut h);
        }
        h.world(&self.world);
        self.works.mix(&mut h);
        for s in self.farm.sets() {
            let r = s.reading();
            h.f64(r.rpm);
            h.f64(r.power);
            h.f64(r.volts);
        }
        for k in self.manager.kept() {
            h.u64(k.id.0);
            h.u64(u64::try_from(k.tier.index()).unwrap_or(0));
            h.u64(k.since);
        }
        h.u64(self.changes);
        h.finish()
    }
}

#[cfg(test)]
mod tests;
