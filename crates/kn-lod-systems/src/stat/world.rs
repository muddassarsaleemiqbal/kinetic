//! The statistical world (`lod-systems.md` §3): every far driven vehicle on its route (a road, a railway, a shipping
//! lane, an airway), stepped at 10 Hz with its phase among the 240 Hz clock's 24 ticks set by its id, so a tick carries
//! a twenty-fourth of them, or skipped through time in long steps. Lanes keep their order (no overtaking yet), so each vehicle's leader is fixed. A tick's steps
//! all read the state before it and are written after, so its result does not depend on the order or the threads it
//! is computed on.

use kn_units::{Kelvin, KilogramsPerCubicMeter};
use rayon::prelude::*;

use super::ring::count;
use super::step::{Around, advance};
use super::{Archetype, Blows, Ring, Route, Soft, StatAgent};

/// The master clock's ticks in a statistical step (240 Hz to 10 Hz).
const GROUPS: u64 = 24;
/// The master clock's rate, Hz.
pub(super) const RATE: f64 = 240.0;
/// Vehicles stepped per task on the thread pool: one takes a microsecond or two.
const TASK: usize = 32;
/// The longest step a skipped vehicle's own dynamics take, s.
const SKIP_INNER: f64 = 0.5;

/// The far vehicles of the world's routes.
#[derive(Clone, Debug)]
pub struct StatWorld {
    first: Route,
    /// Its other routes ([`StatWorld::lay`]).
    others: Vec<Route>,
    kinds: Vec<Archetype>,
    agents: Vec<StatAgent>,
    /// Which route each lane is on, 0 the first, where a lane not laid on another is.
    on: Vec<usize>,
    /// Each lane's vehicles, by their index, in order along the route.
    lanes: Vec<Vec<usize>>,
    /// Each vehicle's place in its lane.
    place: Vec<usize>,
    /// Which vehicles are near: simulated as whole vehicles by the caller, each keeping its place in its lane.
    near: Vec<bool>,
    /// The vehicles that step on each of the clock's ticks, by their index: a tick looks at its own alone.
    groups: [Vec<usize>; 24],
    next: Vec<(usize, StatAgent)>,
}

/// The tick of the clock's round that vehicle or tick `n` falls on.
fn group(n: u64) -> usize {
    usize::try_from(n % GROUPS).unwrap_or(0)
}

impl StatWorld {
    /// An empty world on `ring` with these vehicle archetypes, in air of `air` density at `ambient`.
    #[must_use]
    pub fn new(ring: Ring, kinds: Vec<Archetype>, air: KilogramsPerCubicMeter, ambient: Kelvin) -> Self {
        Self {
            first: Route { ring, medium: air, ambient, block: None, soft: Vec::new(), blows: Vec::new() },
            others: Vec::new(),
            kinds,
            agents: Vec::new(),
            on: Vec::new(),
            lanes: Vec::new(),
            place: Vec::new(),
            near: Vec::new(),
            groups: core::array::from_fn(|_| Vec::new()),
            next: Vec::new(),
        }
    }

    /// Lays another route with `lanes` of its own: a railway, a shipping lane, an airway. False, and nothing laid, if one
    /// of them is on another route already or holds vehicles.
    pub fn lay(&mut self, route: Route, lanes: core::ops::Range<u32>) -> bool {
        let Ok(end) = usize::try_from(lanes.end) else { return false };
        let of = |lane: u32| usize::try_from(lane).ok();
        let taken = |lane: usize| {
            self.on.get(lane).is_some_and(|r| *r != 0) || self.lanes.get(lane).is_some_and(|l| !l.is_empty())
        };
        if lanes.clone().filter_map(of).any(taken) {
            return false;
        }
        self.on.resize(self.on.len().max(end), 0);
        self.others.push(route);
        let index = self.others.len();
        for lane in lanes.filter_map(of) {
            if let Some(on) = self.on.get_mut(lane) {
                *on = index;
            }
        }
        true
    }

    /// Lays `soft` ground along the route that lane `lane` is on, in place of what was there: a field after rain, a track through sand.
    pub fn soften(&mut self, lane: u32, soft: Vec<Soft>) {
        self.route_mut(lane).soft = soft;
    }

    /// Blows `blows` along the route that lane `lane` is on, in place of what did: the wind and the current that the weather now has there.
    pub fn blow(&mut self, lane: u32, blows: Vec<Blows>) {
        self.route_mut(lane).blows = blows;
    }

    fn route_mut(&mut self, lane: u32) -> &mut Route {
        let on = usize::try_from(lane).ok().and_then(|lane| self.on.get(lane)).copied().unwrap_or(0);
        on.checked_sub(1).and_then(|k| self.others.get_mut(k)).unwrap_or(&mut self.first)
    }

    /// How vehicle `k`'s hull floats, with the water in it: its draft, and its metacentric heights. `None` for one with no hull swept, or gone down.
    #[must_use]
    pub fn afloat(&self, k: usize) -> Option<crate::Afloat> {
        let a = self.agents.get(k).filter(|a| !a.stranded.gone())?;
        let kind = self.kind(a)?;
        kind.built.afloat(kn_units::Kilograms::new(kind.weighs(a)), self.route(a.lane).medium)
    }

    /// The route lane `lane` is on.
    #[must_use]
    pub fn route(&self, lane: u32) -> &Route {
        let on = usize::try_from(lane).ok().and_then(|lane| self.on.get(lane)).copied().unwrap_or(0);
        on.checked_sub(1).and_then(|k| self.others.get(k)).unwrap_or(&self.first)
    }

    /// Adds a vehicle, placed in its lane by where it is. `None` if its archetype is unknown.
    pub fn add(&mut self, agent: StatAgent) -> Option<usize> {
        self.kinds.get(usize::try_from(agent.archetype).ok()?)?;
        let lane = usize::try_from(agent.lane).ok()?;
        if self.lanes.len() <= lane {
            self.lanes.resize(lane + 1, Vec::new());
        }
        let index = self.agents.len();
        let at = kn_units::Meters::new(self.route(agent.lane).ring.wrap(agent.at.value()));
        self.agents.push(StatAgent { at, ..agent });
        if let Some(g) = self.groups.get_mut(group(u64::from(agent.id))) {
            g.push(index);
        }
        let agents = &self.agents;
        let at = |k: usize| agents.get(k).map_or(0.0, |a| a.at.value());
        let order = self.lanes.get_mut(lane)?;
        let spot = order.partition_point(|&k| at(k) <= at(index));
        order.insert(spot, index);
        self.place.resize(self.agents.len(), 0);
        self.near.resize(self.agents.len(), false);
        for (i, &k) in order.iter().enumerate() {
            if let Some(p) = self.place.get_mut(k) {
                *p = i;
            }
        }
        Some(index)
    }

    /// Its vehicles.
    #[must_use]
    pub fn agents(&self) -> &[StatAgent] {
        &self.agents
    }

    /// Gives every vehicle of archetype `kind` another driver: one told to stop, or to go on.
    pub fn set_driver(&mut self, kind: usize, driver: super::Driver) {
        if let Some(k) = self.kinds.get_mut(kind) {
            k.driver = driver;
        }
    }

    /// Puts vehicle `k` where and as `agent` has it, in its own lane, as a finer tier that carries it hands it back.
    /// `false` if there is no such vehicle, or it is of another archetype or lane.
    pub fn put(&mut self, k: usize, agent: StatAgent) -> bool {
        let at = kn_units::Meters::new(self.route(agent.lane).ring.wrap(agent.at.value()));
        match self.agents.get_mut(k) {
            Some(a) if a.archetype == agent.archetype && a.lane == agent.lane => {
                *a = StatAgent { at, id: a.id, ..agent };
                true
            }
            _ => false,
        }
    }

    /// Its first route's way.
    #[must_use]
    pub fn ring(&self) -> &Ring {
        &self.first.ring
    }

    /// Steps the vehicles whose phase falls on master tick `now`, each over the ticks since it last stepped.
    pub fn tick(&mut self, now: u64) {
        let mut next = core::mem::take(&mut self.next);
        next.clear();
        // Each from the state before the tick, so side by side.
        let one = |&k: &usize| {
            let last = self.agents.get(k)?.last;
            if now <= last || self.is_near(k) {
                return None;
            }
            let h = count(usize::try_from(now - last).unwrap_or(usize::MAX)) / RATE;
            Some((k, StatAgent { last: now, ..self.stepped(k, h)? }))
        };
        let due = self.groups.get(group(now)).map_or(&[][..], Vec::as_slice);
        next.par_extend(due.par_iter().with_min_len(TASK).filter_map(one));
        self.next = next;
        self.write();
    }

    /// Skips every vehicle `rounds` steps of `per` master ticks each. In each step a lane is taken from its front
    /// (the vehicle with the most room ahead) back, each vehicle's own dynamics in steps of at most [`SKIP_INNER`]
    /// seconds so it still meets each rise and fall of the road, behind its leader's path through the same step. Near
    /// vehicles are skipped as the rest are: the caller sets them down again where they then are.
    pub fn skip(&mut self, rounds: u32, per: u64) {
        let h = count(usize::try_from(per).unwrap_or(usize::MAX)) / RATE;
        let n = libm::ceil(h / SKIP_INNER).max(1.0);
        let (dt, steps) = (h / n, super::ring::index(n).unwrap_or(1));
        for _ in 0..rounds {
            self.next.clear();
            for lane in 0..self.lanes.len() {
                self.skip_lane(lane, (dt, steps), per);
            }
            self.write();
        }
    }

    /// One skip step of a lane, front to back; its results go to `next`.
    fn skip_lane(&mut self, lane: usize, (dt, steps): (f64, usize), per: u64) {
        let Some(order) = self.lanes.get(lane) else { return };
        let len = order.len();
        let room = |k: usize| self.ahead(k).map_or(f64::MAX, |(gap, _)| gap);
        let front = (0..len).max_by(|&i, &j| {
            let (a, b) = (order.get(i).map_or(0.0, |&k| room(k)), order.get(j).map_or(0.0, |&k| room(k)));
            a.total_cmp(&b).then(j.cmp(&i))
        });
        let Some(front) = front else { return };
        // The leader's path through the step: how far it has gone and how fast it goes after each inner step.
        let mut leader: Vec<(f64, f64)> = Vec::new();
        let mut path: Vec<(f64, f64)> = Vec::with_capacity(steps);
        let mut done = Vec::with_capacity(len);
        for j in 0..len {
            let Some(&k) = order.get((front + len - j) % len) else { continue };
            let (Some(start), Some(ahead)) = (self.agents.get(k).copied(), Some(self.ahead(k))) else { continue };
            let Some(kind) = self.kinds.get(usize::try_from(start.archetype).unwrap_or(usize::MAX)) else { continue };
            let Some(around) = self.around(k) else { continue };
            let (mut a, mut moved) = (start, 0.0);
            path.clear();
            for i in 0..steps {
                let seen = ahead.map(|(gap, u)| match (j, leader.get(i.wrapping_sub(1))) {
                    (0, _) => (gap + u * dt * count(i) - moved, u),
                    (_, Some(&(gone, v))) => (gap + gone - moved, v),
                    (_, None) => (gap - moved, u),
                });
                let before = a.odometer.value();
                a = advance(&a, kind, around, seen, dt);
                moved += a.odometer.value() - before;
                path.push((moved, a.speed.value()));
            }
            core::mem::swap(&mut leader, &mut path);
            done.push((k, StatAgent { last: start.last + per, ..a }));
        }
        self.next.extend(done);
    }

    /// A hash of every vehicle's state (FNV-1a over its bits), for determinism checks.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for a in &self.agents {
            for x in [a.at.value(), a.speed.value(), a.fuel.value(), a.charge.value(), a.engine.value()] {
                for b in x.to_bits().to_le_bytes() {
                    h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
                }
            }
        }
        h
    }

    /// Vehicle `k` after a step of `h` seconds, from the state before the step.
    pub(super) fn stepped(&self, k: usize, h: f64) -> Option<StatAgent> {
        let a = self.agents.get(k)?;
        Some(advance(a, self.kind(a)?, self.around(k)?, self.ahead(k), h))
    }

    /// What vehicle `a` is.
    pub(super) fn kind(&self, a: &StatAgent) -> Option<&Archetype> {
        self.kinds.get(usize::try_from(a.archetype).ok()?)
    }

    /// The world around vehicle `k`.
    pub(super) fn around(&self, k: usize) -> Option<Around<'_>> {
        Some(self.route(self.agents.get(k)?.lane).around())
    }

    /// Whether vehicle `k` is near ([`StatWorld::bring_near`]).
    #[must_use]
    pub fn is_near(&self, k: usize) -> bool {
        self.near.get(k).copied().unwrap_or(false)
    }

    /// Sets vehicle `k`'s state and whether it is near.
    pub(super) fn set(&mut self, k: usize, a: StatAgent, near: bool) {
        if let (Some(slot), Some(n)) = (self.agents.get_mut(k), self.near.get_mut(k)) {
            (*slot, *n) = (a, near);
        }
    }

    /// The gap to vehicle `k`'s leader in its lane and the leader's speed, if it has one, at vehicle `k`'s time.
    pub(super) fn ahead(&self, k: usize) -> Option<(f64, f64)> {
        let a = self.agents.get(k)?;
        let lane = self.lanes.get(usize::try_from(a.lane).ok()?)?;
        if lane.len() < 2 {
            return None;
        }
        let leader = self.agents.get(*lane.get((self.place.get(k)? + 1) % lane.len())?)?;
        let kind = self.kinds.get(usize::try_from(leader.archetype).ok()?)?;
        if leader.stranded.gone() {
            return None;
        }
        // The leader where it is at the follower's time: they step on different ticks.
        let ticks = |t: u64| count(usize::try_from(t).unwrap_or(usize::MAX));
        let lag = (ticks(a.last) - ticks(leader.last)) / RATE;
        let u = leader.speed.value();
        let gap = self.route(a.lane).ring.wrap(leader.at.value() + u * lag - a.at.value()) - kind.length.value();
        Some((gap, u))
    }

    fn write(&mut self) {
        for (k, b) in self.next.drain(..) {
            if let Some(a) = self.agents.get_mut(k) {
                *a = b;
            }
        }
    }
}
