//! L1, the living town (`lod.md` §5.1; plan 1.41): a thousand cars at ×1 on the streets of a town 4 km across and ten
//! thousand more on the 128 km of road beyond it, while the player drives round its middle blocks at 40 m/s and the
//! level-of-detail manager decides, sixty times a second, which cars are what:
//!
//! - **LOD0** within 30 m: the whole car, its engine cylinder by cylinder behind its clutch and box ([`super::Power`]).
//! - **LOD1** within 70 m: the whole car behind its engine's map, at 60 Hz.
//! - **LOD2** within 320 m: its reduced tree behind its engine's map, at 30 Hz.
//! - **LOD3** beyond, every car having a driver on its street: a statistical vehicle, as all the world's traffic is.
//!
//! Each car near by is a world of its own, stepped as a task beside the others: its driver keeps it clear of the car
//! ahead, near or far, through its statistical twin, which holds its lane. A car is built and its engine run up off the
//! simulation's threads and taken up at a tick fixed when it was asked for.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Instant;

use kn_couple_lod::Levels;
use kn_lod_core::{PinMask, SIM_BUDGET_WU, SimEntityId, SimLod, TierCosts, WorkUnits};
use kn_lod_manager::{Inputs, PrepKind, Seen};
use kn_lod_systems::{Archetype, Drawn, Ring, StatAgent, StatWorld};
use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond};
use rayon::prelude::*;

use self::near::{Built, Near};
use self::streets::{Street, Tour, traffic};
use super::{Car, Standing, Waves};
use crate::DT_COUPLED;

mod keep;
mod near;
mod streets;
#[cfg(test)]
mod tests;

pub use near::Jump;

/// Cars on a street and beyond the town at ×1.
const EACH: usize = 200;
const BEYOND: usize = 10_000;
/// A street's lanes, and the open road's, and that road's length, m.
const LANES: usize = 2;
const OPEN: usize = 4;
const ROAD: f64 = 128_000.0;
/// What drivers want, m/s: in town by lane, and on the open road.
const TOWN_SPEEDS: [f64; 2] = [16.0, 20.0];
const OPEN_SPEED: f64 = 25.0;
/// A car's dampers, N·s/m, and how long it stands before it is copied, steps.
const DAMPING: f64 = 4_000.0;
const STANDS: usize = 960;
/// A car's cost a frame at 240 Hz, work units: 12 a link or a tyre (`lod.md` §3.3) and an engine's cylinders; and a
/// change's.
const LINK: u64 = 12;
const ENGINE: u64 = 140;
const SWITCH: u64 = 300;
/// The height of the eyes of a player on the ground, m.
pub(super) const EYE: f64 = 1.5;
/// The half angle the player sees, as its cosine, and a car's bounding radius, mm.
const SEES: f64 = 0.7;
const RADIUS: u64 = 3_000;

/// The town's size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LivingSize {
    /// How many times five streets it has.
    pub streets: usize,
    /// Cars on each.
    pub each: usize,
    /// Cars beyond the town.
    pub beyond: usize,
}

/// What has happened in the town.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LivingReading {
    /// Steps taken.
    pub steps: u64,
    /// Cars at LOD0, LOD1, LOD2 and LOD3 now, those beyond the town not counted.
    pub tiers: [usize; 4],
    /// Changes so far across each boundary, LOD0 and 1, 1 and 2, 2 and 3: to the finer tier, and to the coarser.
    pub finer: [u32; 3],
    /// See `finer`.
    pub coarser: [u32; 3],
    /// The most a change moved a car.
    pub jump: Jump,
    /// The manager's cost of what is held now, work units.
    pub cost: u64,
    /// Seconds the last step took: choosing and changing tiers, and altogether.
    pub lod: f64,
    /// See `lod`.
    pub total: f64,
}

/// The town.
pub struct LivingTown {
    streets: Vec<Street>,
    beyond: StatWorld,
    kinds: Vec<Arc<Archetype>>,
    standing: Arc<Standing>,
    levels: Levels<Built>,
    /// The cars near by, in the order of their ids, and those built and not yet set down.
    near: BTreeMap<SimEntityId, Near>,
    built: BTreeMap<SimEntityId, Car>,
    /// What the builds under way were asked for.
    asked: BTreeMap<(SimEntityId, SimLod), Request>,
    tour: Option<Tour>,
    /// A player led by another scene or a camera, in place of the tour. Set again before each frame, and no part of a
    /// save.
    led: Option<Player>,
    /// The wind over the town, east and north, m/s, set as `led` is.
    wind: (f64, f64),
    reading: LivingReading,
}

/// The town's player: where they are, which way they look, and their velocity, each east and north, m and m/s; and
/// their eye's height, m.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Player {
    /// Where they are.
    pub place: (f64, f64),
    /// Which way they look.
    pub way: (f64, f64),
    /// Their velocity.
    pub velocity: (f64, f64),
    /// Their eye's height.
    pub eye: f64,
}

/// What there is of the town to draw.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LivingMap {
    /// Each street from end to end, east and north, m.
    pub streets: Vec<[(f64, f64); 2]>,
    /// Each car: where it is, east, north and up, m, the way it goes, and its tier.
    pub cars: Vec<([f64; 3], (f64, f64), usize)>,
}

/// What an engine is run up to: its car as it was and what its driver asked. None for a car's body.
type Request = Option<(StatAgent, Drawn)>;

/// The work of a build for `tier`.
fn work(
    kinds: &[Arc<Archetype>],
    standing: &Arc<Standing>,
    tier: SimLod,
    request: Request,
) -> impl FnOnce() -> Built + Send + 'static {
    let kind = request.and_then(|(a, _)| kinds.get(usize::try_from(a.archetype).ok()?)).cloned();
    let standing = Arc::clone(standing);
    move || match (tier, request.zip(kind)) {
        (SimLod::Lumped, _) => Built::car(&standing),
        (_, Some(((agent, drawn), kind))) => Built::engine(&kind, &agent, &drawn),
        _ => Built::Engine(None),
    }
}

/// Car `k` of street `street`'s id.
fn id(street: usize, k: usize) -> SimEntityId {
    let wide = |n: usize| u64::try_from(n).unwrap_or(u64::MAX);
    SimEntityId(wide(street) * 1_000_000 + wide(k))
}

/// The street and number an id names.
fn named(id: SimEntityId) -> (usize, usize) {
    let index = |n: u64| usize::try_from(n).unwrap_or(usize::MAX);
    (index(id.0 / 1_000_000), index(id.0 % 1_000_000))
}

/// Metres as the manager's whole millimetres: added to 3 × 2⁵¹, a whole number's bits are its own past that number's.
fn mm(x: f64) -> i64 {
    const FROM: f64 = 6_755_399_441_055_744.0;
    (libm::round(x * 1e3).clamp(-1e15, 1e15) + FROM).to_bits().cast_signed() - FROM.to_bits().cast_signed()
}

/// A tier's place in [`LivingReading::tiers`].
fn slot(tier: SimLod) -> usize {
    tier.index().min(3)
}

impl LivingTown {
    /// L1 at scale `k`. `None` if a part cannot be built.
    #[must_use]
    pub fn new(k: u32) -> Option<Self> {
        let k = usize::try_from(k.max(1)).ok()?;
        Self::sized(LivingSize { streets: k, each: EACH, beyond: BEYOND * k }, 2)
    }

    /// A town of `size`, its builds on `threads` threads of their own.
    #[must_use]
    pub fn sized(size: LivingSize, threads: usize) -> Option<Self> {
        let mut car = Car::new(0.0, DAMPING)?;
        for _ in 0..STANDS {
            if !car.step(&Waves::default(), 0.0) {
                return None;
            }
        }
        let kind = car.archetype()?;
        let driven = |v: f64| {
            let mut kind = kind.clone();
            kind.driver.desired = MetersPerSecond::new(v);
            kind
        };
        let kinds: Vec<Archetype> = TOWN_SPEEDS.iter().map(|&v| driven(v)).collect();
        let streets = Street::town(size.streets, &kinds, (size.each, LANES))?;
        let hill = |k: u32| {
            let turn = |waves: f64| core::f64::consts::TAU * waves * f64::from(k) / 1_280.0;
            Meters::new(20.0 * libm::sin(turn(8.0)) + 6.0 * libm::sin(turn(37.0)))
        };
        let open = Ring::new(Meters::new(ROAD / 1_280.0), &(0..1_280).map(hill).collect::<Vec<_>>())?;
        let speed = MetersPerSecond::new(0.9 * OPEN_SPEED);
        let beyond = traffic(open, vec![driven(OPEN_SPEED)], (size.beyond, OPEN), speed)?;
        let whole = costs(&car);
        let standing = Arc::new(car.standing()?);
        let mut levels = Levels::new(SIM_BUDGET_WU, threads);
        for (s, street) in streets.iter().enumerate() {
            for k in 0..street.traffic.agents().len() {
                levels.manager.add(id(s, k), (whole, WorkUnits(SWITCH)), SimLod::Statistical);
            }
        }
        let (near, built, asked) = (BTreeMap::new(), BTreeMap::new(), BTreeMap::new());
        let reading = LivingReading { tiers: [0, 0, 0, 5 * size.streets * size.each], ..LivingReading::default() };
        let kinds = kinds.into_iter().map(Arc::new).collect();
        let tour = Some(Tour::new(size.streets));
        Some(Self {
            streets,
            beyond,
            kinds,
            standing,
            levels,
            near,
            built,
            asked,
            tour,
            led: None,
            wind: (0.0, 0.0),
            reading,
        })
    }

    /// Sends the player away: every car goes on as a statistical one.
    #[must_use]
    pub fn unseen(mut self) -> Self {
        self.tour = None;
        self
    }

    /// Leads the player, and leaves the town `budget` a frame.
    pub(super) const fn lead(&mut self, player: Player, budget: WorkUnits) {
        self.led = Some(player);
        self.levels.manager.set_budget(budget);
    }

    /// Has the player be `led`, or drive their own way through the town.
    pub const fn stand(&mut self, led: Option<Player>) {
        self.led = led;
    }

    /// Blows `wind`, east and north, m/s, over the town: each street's cars, near and far, meet it as their way has it. The road beyond, which goes round the town, meets it all ways in turn.
    pub fn blow(&mut self, wind: (f64, f64)) {
        self.wind = wind;
        self.streets.iter_mut().for_each(|s| s.blow(wind));
        let length = Meters::new(ROAD);
        self.beyond.blow(0, kn_couple_lod::ringed(length, 64, |_| (DVec3::new(wind.0, 0.0, -wind.1), DVec3::ZERO)));
    }

    /// The wind over the town, east and north, m/s.
    #[must_use]
    pub const fn wind(&self) -> (f64, f64) {
        self.wind
    }

    /// What there is of it to draw.
    #[must_use]
    pub fn map(&self) -> LivingMap {
        let ends = |s: &Street| [0.0, 1.0].map(|share| s.along(share));
        let cars = self.streets.iter().enumerate().flat_map(|(i, s)| {
            let tier = move |k: usize| self.levels.manager.tier(id(i, k)).map_or(3, slot);
            s.traffic.agents().iter().enumerate().map(move |(k, a)| (s.place(a.at, a.lane), s.way(), tier(k)))
        });
        LivingMap { streets: self.streets.iter().map(ends).collect(), cars: cars.collect() }
    }

    /// Where its player is.
    #[must_use]
    pub fn player(&self) -> Option<Player> {
        let touring = self.tour.as_ref().map(|tour| {
            let (place, way) = tour.at(crate::time_of(self.reading.steps, DT_COUPLED));
            Player { place, way, velocity: (way.0 * streets::DRIVES, way.1 * streets::DRIVES), eye: EYE }
        });
        self.led.or(touring)
    }

    /// One of its cars standing, to copy.
    pub(super) const fn standing(&self) -> &Arc<Standing> {
        &self.standing
    }

    /// Car `k` of street `s`: its tier, its books, where it is on the map, m, and its body where it has one.
    pub(super) fn car(&self, s: usize, k: usize) -> Option<(SimLod, &StatAgent, [f64; 3], Option<&Car>)> {
        let street = self.streets.get(s)?;
        let a = street.traffic.agents().get(k)?;
        let near = self.near.get(&id(s, k)).map(|n| &n.car);
        Some((self.levels.manager.tier(id(s, k))?, a, street.place(a.at, a.lane), near))
    }

    /// How far car `k` of street `s` rides over where it would stand, m. `None` where it is a statistical one.
    pub(super) fn lift(&self, s: usize, k: usize) -> Option<f64> {
        let car = &self.near.get(&id(s, k))?.car;
        Some(self.standing.lift(car, &self.streets.get(s)?.road))
    }

    /// What car `k` of street `s` is to the statistical world.
    pub(super) fn kind(&self, s: usize, k: usize) -> Option<&Archetype> {
        let a = self.streets.get(s)?.traffic.agents().get(k)?;
        Some(self.kinds.get(usize::try_from(a.archetype).ok()?)?.as_ref())
    }

    /// The manager's view of every car of the town: where it is, how fast it closes, and whether the player sees it.
    fn seen(&self, p: &Player) -> ([i64; 3], Vec<(SimEntityId, Inputs)>) {
        let (player, way, speed) = (p.place, p.way, p.velocity);
        let mut out = Vec::new();
        for (s, street) in self.streets.iter().enumerate() {
            let along = street.way();
            for (k, a) in street.traffic.agents().iter().enumerate() {
                let [x, y, z] = street.place(a.at, a.lane);
                let (dx, dy) = (x - player.0, y - player.1);
                let far = libm::hypot(dx, dy).max(1e-3);
                let v = a.speed.value();
                let closing = ((speed.0 - along.0 * v) * dx + (speed.1 - along.1 * v) * dy) / far;
                let seen = Seen {
                    position: [mm(x), mm(y), mm(z)],
                    radius: RADIUS,
                    closing: mm(closing),
                    in_frustum: (dx * way.0 + dy * way.1) / far > SEES,
                    working: false,
                };
                out.push((id(s, k), Inputs { seen, pins: PinMask::NONE, route: true, asleep: false }));
            }
        }
        ([mm(player.0), mm(player.1), mm(p.eye)], out)
    }

    /// The tiers chosen and changed before the step from tick `now`.
    fn choose(&mut self, now: u64) {
        if !now.is_multiple_of(4) {
            return;
        }
        let Some(player) = self.player() else { return };
        let (anchor, inputs) = self.seen(&player);
        let (near, streets, asked) = (&self.near, &self.streets, &mut self.asked);
        let (kinds, standing) = (&self.kinds, &self.standing);
        let boundary = self.levels.boundary(now, (anchor, &inputs), |id, tier| {
            let (s, k) = named(id);
            let agent = streets.get(s).and_then(|s| s.traffic.agents().get(k)).copied();
            let request = agent.zip(near.get(&id).map(|n| n.drawn));
            asked.insert((id, tier), request);
            (PrepKind::Standard, work(kinds, standing, tier, request))
        });
        let Some(boundary) = boundary else { return };
        for (job, tier, result) in boundary.built {
            self.asked.remove(&(job.entity, tier));
            match result {
                Some(Built::Car(Some(car))) => {
                    self.built.insert(job.entity, *car);
                }
                Some(Built::Engine(run)) => {
                    if let Some(n) = self.near.get_mut(&job.entity) {
                        n.take(run.map(|r| *r));
                    }
                }
                _ => {}
            }
        }
        for id in &boundary.evaluation.evicted {
            self.built.remove(id);
            if let Some(n) = self.near.get_mut(id) {
                n.take(None);
            }
        }
        for c in &boundary.evaluation.taken {
            let mut tier = c.from;
            while tier != c.to {
                let next = if c.to < tier { tier.finer() } else { tier.coarser() };
                let Some(next) = next else { break };
                self.change(c.entity, (tier, next), now);
                tier = next;
            }
        }
        self.reading.cost = boundary.evaluation.total.0;
    }

    /// Changes one car from a tier to the one beside it at tick `now`.
    fn change(&mut self, id: SimEntityId, (from, to): (SimLod, SimLod), now: u64) {
        // Brought up to the clock before anything about it changes.
        self.drive(now, Some(id));
        let (s, k) = named(id);
        let Some(street) = self.streets.get_mut(s) else { return };
        match (from, to) {
            (SimLod::Statistical, SimLod::Lumped) => {
                let car = self.built.remove(&id).or_else(|| match Built::car(&self.standing) {
                    Built::Car(car) => car.map(|c| *c),
                    Built::Engine(_) => None,
                });
                let Some((car, a)) = car.zip(street.traffic.bring_near(k, now)) else { return };
                if let Some(n) = Near::arrive((&self.standing, car), (s, k), &street.road, (id.0, &a)) {
                    self.near.insert(id, n);
                }
            }
            (SimLod::Lumped, SimLod::Statistical) => {
                self.near.remove(&id);
                street.traffic.send_far(k);
            }
            _ => {
                let a = street.traffic.agents().get(k).copied();
                let kind = a.and_then(|a| self.kinds.get(usize::try_from(a.archetype).ok()?));
                let Some(((n, a), kind)) = self.near.get_mut(&id).zip(a).zip(kind) else { return };
                let jump = n.change((from, to), kind, &a);
                let most = &mut self.reading.jump;
                *most = Jump { place: most.place.max(jump.place), speed: most.speed.max(jump.speed) };
            }
        }
        for (t, by) in [(from, 0), (to, 1)] {
            if let Some(n) = self.reading.tiers.get_mut(slot(t)) {
                *n = (*n + by).saturating_sub(1 - by);
            }
        }
        let across = if to < from { &mut self.reading.finer } else { &mut self.reading.coarser };
        if let Some(n) = across.get_mut(from.min(to).index()) {
            *n += 1;
        }
    }

    /// The near cars whose steps fall due at tick `now`, or car `only` whatever its rate, stepped to it: what each
    /// driver asks, the steps side by side, and their twins told.
    fn drive(&mut self, now: u64, only: Option<SimEntityId>) {
        for (&id, n) in &mut self.near {
            n.steps = only.is_none_or(|o| o == id) && n.due(now, only.is_some());
            if n.steps {
                let drawn = self.streets.get_mut(n.street).and_then(|s| s.traffic.drive(n.k, now));
                n.drawn = drawn.unwrap_or_default();
            }
        }
        let (streets, kinds) = (&self.streets, &self.kinds);
        self.near.par_iter_mut().filter(|(_, n)| n.steps).for_each(|(_, n)| {
            let Some(street) = streets.get(n.street) else { return };
            let a = street.traffic.agents().get(n.k);
            if let Some(kind) = a.and_then(|a| kinds.get(usize::try_from(a.archetype).ok()?)) {
                n.step(&street.road, kind);
            }
        });
        for n in self.near.values().filter(|n| n.steps) {
            if let Some(s) = self.streets.get_mut(n.street) {
                n.tell(s);
            }
        }
    }

    /// One 240 Hz step, on every thread there is: a lone car's step, as those it is built with, leaves its thread by
    /// itself ([`kn_physics::wide`]).
    pub fn step(&mut self) {
        kn_physics::wide(|| self.tick());
    }

    fn tick(&mut self) {
        let started = Instant::now();
        let now = self.reading.steps;
        self.choose(now);
        self.reading.lod = started.elapsed().as_secs_f64();
        let now = now + 1;
        let beyond = &mut self.beyond;
        let streets = &mut self.streets;
        rayon::join(|| beyond.tick(now), || streets.par_iter_mut().for_each(|s| s.traffic.tick(now)));
        self.drive(now, None);
        self.reading.steps = now;
        self.reading.total = started.elapsed().as_secs_f64();
    }

    /// What has happened so far.
    #[must_use]
    pub fn reading(&self) -> LivingReading {
        self.reading
    }

    /// Cars near by whose tyres' rows could not all be set or whose change of tier failed.
    #[must_use]
    pub fn faults(&self) -> usize {
        self.near.values().filter(|n| !n.fine).count()
    }

    /// Its cars, and those beyond it.
    #[must_use]
    pub fn size(&self) -> (usize, usize) {
        (self.streets.iter().map(|s| s.traffic.agents().len()).sum(), self.beyond.agents().len())
    }

    /// What went on in it, in words.
    pub(super) fn notes(&self) -> Vec<(&'static str, String)> {
        let (r, (town, beyond), (_, room)) = (self.reading, self.size(), self.books());
        let list = |n: &[u32]| n.iter().map(u32::to_string).collect::<Vec<_>>().join(", ");
        vec![
            ("cars in the town, and beyond", format!("{town}, {beyond}")),
            ("at LOD0, 1, 2 and 3 now", r.tiers.map(|n| n.to_string()).join(", ")),
            ("came nearer across LOD0/1, 1/2, 2/3", list(&r.finer)),
            ("went farther", list(&r.coarser)),
            ("work units held", format!("{} of {}", r.cost, SIM_BUDGET_WU.0)),
            ("the most a change moved a car", format!("{:.1e} m, {:.1e} m/s", r.jump.place, r.jump.speed)),
            ("least room between two cars", format!("{room:.1} m")),
        ]
    }

    /// What the town's cars have between them: the distance they have run, m, and the fuel they carry, kg; and the
    /// least room between two in a lane, m.
    #[must_use]
    pub fn books(&self) -> ([f64; 2], f64) {
        let (mut sums, mut least) = ([0.0, 0.0], f64::INFINITY);
        for s in &self.streets {
            for a in s.traffic.agents() {
                sums = [sums[0] + a.odometer.value(), sums[1] + a.fuel.value()];
            }
            least = least.min(s.traffic.least_room().value());
        }
        (sums, least)
    }
}

/// What a car costs a frame at each tier, from its own links and tyres.
fn costs(car: &Car) -> TierCosts {
    let parts = u64::try_from(car.world.export().bodies.len()).unwrap_or(u64::MAX);
    let whole = LINK * (parts + 4);
    // Its frame, wheels and carriers.
    let reduced = LINK * (9 + 4);
    TierCosts([whole + ENGINE, whole / 4, reduced / 8, 0, 0].map(WorkUnits))
}
