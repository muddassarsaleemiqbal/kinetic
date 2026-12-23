//! The dozers' cabs: what their instruments show, and their levers, which a person can take from the operator.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use kn_physics::BodyId;

use super::machine::Reading;
use super::route::{Ask, Route};
use crate::terrain::dozer::{TRAVEL, TURN};

/// How fast a person's lever moves the blade, m/s, how far the blade may lag it, m, and how fast his other one changes the
/// speed asked of the tracks, m/s².
const HAND: f64 = 0.35;
const LAG: f64 = 0.2;
const SLEW: f64 = 1.0;

/// A person's hands on the levers, each from −1 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hands {
    /// The tracks ahead (+) or back.
    pub drive: f64,
    /// The machine turned left (+) or right.
    pub turn: f64,
    /// The blade up (+) or down; let go, it stays where it is.
    pub blade: f64,
}

impl Hands {
    /// The ask of the tracks and of the blade over the coming step, `h` long, by these hands, the blade's edge at `edge`: `route` keeps
    /// both, so that its operator goes on from them when the levers are his again.
    pub(super) fn ask(self, route: &mut Route, edge: f64, h: f64) -> Ask {
        let lever = |x: f64| x.clamp(-1.0, 1.0);
        let step = SLEW * h;
        route.speed = (TRAVEL * lever(self.drive)).clamp(route.speed - step, route.speed + step);
        route.blade = lifted(route.blade, self.blade, edge, h);
        route.crept = 0.0;
        Ask { speed: route.speed, yaw: TURN * lever(self.turn) }
    }
}

/// Where a blade held at `held`, its edge at `edge`, is asked to be a step `h` on, its lever at `lever`.
pub(super) fn lifted(held: f64, lever: f64, edge: f64, h: f64) -> f64 {
    (held + HAND * lever.clamp(-1.0, 1.0) * h).clamp(edge - LAG, edge + LAG)
}

/// What a dozer shows the scene that reads it: the time its tracks' rows and ruts took, ns, summed, and its reading
/// after its last step; and the hands on its levers, where a person has them.
#[derive(Debug, Default)]
pub struct Gauge {
    clock: AtomicU64,
    reading: Mutex<Reading>,
    hands: Mutex<Option<Hands>>,
    /// The laser's switch, and how often its tripod has been kicked or set up again.
    laser: AtomicBool,
    kicks: AtomicU64,
}

impl Gauge {
    /// The tracks' time so far, ns.
    #[must_use]
    pub fn nanos(&self) -> u64 {
        self.clock.load(Ordering::Relaxed)
    }

    /// The dozer's reading after its last step.
    #[must_use]
    pub fn reading(&self) -> Reading {
        *self.reading.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// The hands on its levers; none while its operator has them.
    #[must_use]
    pub fn hands(&self) -> Option<Hands> {
        *self.hands.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Whether its blade is to follow the laser, and how often the tripod has been kicked or set up again.
    #[must_use]
    pub fn laser(&self) -> (bool, u64) {
        (self.laser.load(Ordering::Relaxed), self.kicks.load(Ordering::Relaxed))
    }

    /// Switches the laser's guide on or off.
    pub(super) fn guide(&self, on: bool) {
        self.laser.store(on, Ordering::Relaxed);
    }

    pub(super) fn show(&self, reading: Reading) {
        *self.reading.lock().unwrap_or_else(PoisonError::into_inner) = reading;
    }

    pub(super) fn add(&self, start: Instant) {
        let ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        self.clock.fetch_add(ns, Ordering::Relaxed);
    }
}

/// The cabs of a site's dozers.
#[derive(Clone, Default)]
pub struct Cabs {
    gauges: Vec<Arc<Gauge>>,
    hulls: Vec<BodyId>,
}

impl Cabs {
    /// The cabs of the dozers `each` shows: its gauge and its hull.
    pub(crate) fn of(each: impl IntoIterator<Item = (Arc<Gauge>, BodyId)>) -> Self {
        let mut out = Self::default();
        for (gauge, hull) in each {
            out.gauges.push(gauge);
            out.hulls.push(hull);
        }
        out
    }

    /// Each dozer's instruments after the last step.
    #[must_use]
    pub fn readings(&self) -> Vec<Reading> {
        self.gauges.iter().map(|g| g.reading()).collect()
    }

    /// Dozer `k`'s levers put in a person's `hands`, or given back to its operator with `None`.
    pub fn take(&self, k: usize, hands: Option<Hands>) {
        if let Some(g) = self.gauges.get(k) {
            *g.hands.lock().unwrap_or_else(PoisonError::into_inner) = hands;
        }
    }

    /// Switches dozer `k`'s blade to its laser, or back.
    pub fn guide(&self, k: usize) {
        if let Some(g) = self.gauges.get(k) {
            g.laser.fetch_xor(true, Ordering::Relaxed);
        }
    }

    /// Kicks a leg of dozer `k`'s laser's tripod, or sets it up again.
    pub fn kick(&self, k: usize) {
        if let Some(g) = self.gauges.get(k) {
            g.kicks.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Whether a person has dozer `k`'s levers.
    #[must_use]
    pub fn taken(&self, k: usize) -> bool {
        self.gauges.get(k).is_some_and(|g| g.hands().is_some())
    }

    /// Each dozer's hull.
    #[must_use]
    pub fn hulls(&self) -> &[BodyId] {
        &self.hulls
    }
}
