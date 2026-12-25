//! C1's scene, its budget and its measurement: T2's field laid in bands, with its hundred pickups, `k` fields side by
//! side at scale `k`.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};

use super::Pickup;
use super::drive::Phase;
use super::ground::{crossings, ground};
use crate::machines::powertrain::Power;
use crate::save::{RoundTrip, go_on};
use crate::terrain::mud::{ENDS, FIELD, LANES, Lane, PER_LANE, RADIUS};
use crate::terrain::{Machine, Site};
use crate::traction::c2::{Budget, Measured};

/// C1's budget at 1× (a hundred pickups), ms a 60 fps frame of four steps: the traction's share (the tyres' rows and
/// ruts) and the whole, average and worst (`tyres-tracks-rail.md` §6.2).
pub const BUDGET: Budget = Budget { traction: (0.8, 1.5), total: (7.0, 11.0) };

/// What a pickup showed after its last step: its body's centre and its speed along its heading, m/s; what its driver
/// was doing and how far round its lane it should be, m; each arm's angle up from where it was built, rad; and for
/// each tyre (rear left, rear right, front left, front right) its thrust along its heading, its load and its compaction
/// resistance, N, its sinkage, m, its slip, and whether it stood on soft ground.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Reading {
    /// The body's centre.
    pub at: DVec3,
    /// Its speed along its heading.
    pub speed: f64,
    /// What its driver was doing.
    pub phase: Phase,
    /// How far round its lane it should be.
    pub s: f64,
    /// Each arm's angle.
    pub arms: Vec<f64>,
    /// Each tyre's thrust.
    pub thrust: Vec<f64>,
    /// Each tyre's load.
    pub loads: Vec<f64>,
    /// Each tyre's compaction resistance.
    pub resist: Vec<f64>,
    /// Each tyre's sinkage.
    pub sinkage: Vec<f64>,
    /// Each tyre's slip.
    pub slip: Vec<f64>,
    /// Whether each tyre stood on soft ground.
    pub soft: Vec<bool>,
    /// What its engine and its axles were doing, where it has them.
    pub power: Option<Power>,
}

/// What a pickup shows the scene: its tyres' time, ns, summed, and its reading.
#[derive(Debug, Default)]
pub struct Gauge {
    clock: AtomicU64,
    reading: Mutex<Reading>,
}

impl Gauge {
    pub(super) fn add(&self, start: Instant) {
        let ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        self.clock.fetch_add(ns, Ordering::Relaxed);
    }

    pub(super) fn set(&self, reading: Reading) {
        *self.reading.lock().unwrap_or_else(PoisonError::into_inner) = reading;
    }

    pub(crate) fn reading(&self) -> Reading {
        self.reading.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }
}

/// `fields` fields' pickups, `per_lane` spaced evenly round each of the lanes `lanes`, numbered from `first`, the first
/// field's corner at `from`, m east and south; and each one's gauge. `None` where one cannot be built.
pub(crate) fn pickups(
    world: &mut World,
    (fields, lanes, per_lane): (u32, &[u32], u32),
    (first, from): (u32, [f64; 2]),
) -> Option<Vec<(Pickup, Arc<Gauge>)>> {
    let mut out = Vec::new();
    let mut id = first;
    for field in 0..fields {
        for l in lanes.iter().filter(|l| **l < LANES) {
            let z = from[1] + FIELD * f64::from(field) + FIELD / f64::from(LANES) * (f64::from(*l) + 0.5);
            let lane = Lane { z, ends: ENDS.map(|x| from[0] + x), radius: RADIUS };
            out.extend(round(world, lane, (id, per_lane))?);
            id += per_lane;
        }
    }
    Some(out)
}

/// `count` pickups numbered from `first`, spaced evenly round `lane`; and each one's gauge.
pub(crate) fn round(world: &mut World, lane: Lane, (first, count): (u32, u32)) -> Option<Vec<(Pickup, Arc<Gauge>)>> {
    let spaced = |v: u32| {
        let gauge = Arc::new(Gauge::default());
        let s = lane.length() * f64::from(v) / f64::from(count.max(1));
        Some((Pickup::new(world, first + v, (lane, s), Arc::clone(&gauge))?, gauge))
    };
    (0..count).map(spaced).collect()
}

/// C1 at scale `k`: `k` fields, each with its hundred pickups.
pub struct Scene {
    /// The site: the world, the terrain and the pickups.
    pub site: Site,
    gauges: Vec<Arc<Gauge>>,
}

impl Scene {
    /// `k` fields, ten pickups to each of their ten lanes; `None` where a pickup cannot be built.
    #[must_use]
    pub fn new(k: u32) -> Option<Self> {
        let all: Vec<u32> = (0..LANES).collect();
        Self::with(k, &all, PER_LANE)
    }

    /// `k` fields with `per_lane` pickups spaced evenly round each of the lanes `lanes`.
    #[must_use]
    pub fn with(k: u32, lanes: &[u32], per_lane: u32) -> Option<Self> {
        Self::built(k, lanes, per_lane, false)
    }

    /// [`Self::with`], each pickup driven by its own engine through its driveline (`crate::machines::powertrain`).
    #[must_use]
    pub fn powered(k: u32, lanes: &[u32], per_lane: u32) -> Option<Self> {
        Self::built(k, lanes, per_lane, true)
    }

    fn built(k: u32, lanes: &[u32], per_lane: u32, powered: bool) -> Option<Self> {
        let fields = k.max(1);
        let mut world = World::new(Settings::default());
        world.set_machine_solver(true);
        let pickups = pickups(&mut world, (fields, lanes, per_lane), (1, [0.0, 0.0]))?;
        let (mut machines, mut gauges): (Vec<Box<dyn Machine>>, _) = (Vec::new(), Vec::new());
        for (id, (pickup, gauge)) in (1u32..).zip(pickups) {
            let pickup = if powered { pickup.powered(&mut world, id)? } else { pickup };
            machines.push(Box::new(pickup));
            gauges.push(gauge);
        }
        let mut terrain = Terrain::new(ground(fields));
        crossings(&mut terrain, fields, [0.0, 0.0]);
        Some(Self { site: Site::new(world, terrain, Weather::default(), machines), gauges })
    }

    /// One 60 fps frame of four steps: its wall time, ms, the whole and the tyres' share.
    pub fn frame(&mut self) -> (f64, f64) {
        let before: u64 = self.gauges.iter().map(|g| g.clock.load(Ordering::Relaxed)).sum();
        let start = Instant::now();
        let _ = self.site.frame();
        let total = start.elapsed().as_secs_f64() * 1e3;
        let after: u64 = self.gauges.iter().map(|g| g.clock.load(Ordering::Relaxed)).sum();
        (total, u32::try_from(after.saturating_sub(before) / 1000).map_or(f64::MAX, f64::from) / 1e3)
    }

    /// What each pickup showed after the last step.
    #[must_use]
    pub fn readings(&self) -> Vec<Reading> {
        self.gauges.iter().map(|g| g.reading()).collect()
    }
}

/// `k` fields run `warm` frames, then `frames` timed. `None` if the scene cannot be built.
#[must_use]
pub fn measure(k: u32, warm: u32, frames: u32) -> Option<Measured> {
    let mut scene = Scene::new(k)?;
    for _ in 0..warm {
        let _ = scene.frame();
    }
    let mut m = Measured::default();
    for _ in 0..frames {
        let (total, traction) = scene.frame();
        m.traction = (m.traction.0 + traction, m.traction.1.max(traction));
        m.total = (m.total.0 + total, m.total.1.max(total));
    }
    let n = f64::from(frames.max(1));
    (m.traction.0, m.total.0) = (m.traction.0 / n, m.total.0 / n);
    Some(m)
}

/// C1 saved after `before` frames and read back into a fresh scene, then run `after` more ([`crate::save::go_on`]).
/// `None` if the scene cannot be built.
#[must_use]
pub fn round_trip(k: u32, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    Some(go_on(Scene::new(k)?.site, Scene::new(k)?.site, before, after))
}

/// The site's hash after `frames` frames of `per_lane` pickups on each of `lanes` in one field, on the pool's threads
/// and on a pool of one thread.
#[must_use]
pub fn determinism(lanes: &[u32], per_lane: u32, frames: u32) -> (Option<u64>, Option<u64>) {
    let run = || {
        let mut scene = Scene::with(1, lanes, per_lane)?;
        for _ in 0..frames {
            let _ = scene.frame();
        }
        Some(scene.site.hash())
    };
    let wide = run();
    let one = rayon::ThreadPoolBuilder::new().num_threads(1).build().ok().and_then(|pool| pool.install(run));
    (wide, one)
}
