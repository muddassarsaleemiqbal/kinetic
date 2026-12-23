//! C4's scene, its budget and its measurement: T4's field (`terrain.md` §7.1), pressed by its traffic, with its four
//! tractors' strips, `k` fields side by side at scale `k`.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock, PoisonError};
use std::time::Instant;

use kn_couple_terrain::{Boulders, Stones};
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_tool::Guard;
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata};
use kn_units::Meters;

use super::tractor::inner;
use super::{Holds, Tractor};
use crate::machines::powertrain::Power;
use crate::save::{RoundTrip, go_on};
use crate::terrain::dozer::f64_of;
use crate::terrain::tillage::{FIELD, STRIP, STRIPS, path, press_fields, tractor};
use crate::terrain::{Machine, Site};
use crate::traction::c2::{Budget, Measured};

/// C4's budget at 1× (four tractors), ms a 60 fps frame of four steps: the traction's share (the tyres' rows and
/// ruts) and the whole, average and worst (`tyres-tracks-rail.md` §6.2).
pub const BUDGET: Budget = Budget { traction: (0.3, 0.7), total: (3.5, 6.0) };

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;

/// Where a band of clay lies across the field, m along it.
pub const CLAY: [f64; 2] = [46.0, 62.0];

/// The stones of a stony field: a hundredth of the ground, of 0.2 to 0.45 m; and their number in the terrain's commits, no tool's.
pub const STONES: Stones = Stones { share: 0.01, sizes: [Meters::new(0.2), Meters::new(0.45)] };
const TILL: u32 = 900;

/// What a field is of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Field {
    /// Loam over clay.
    Loam,
    /// The same with a band of clay across it ([`CLAY`]).
    Banded,
    /// Loam with stones in it ([`STONES`]).
    Stony,
}

/// Lays [`CLAY`] across the tile that the field lies in.
fn lay_clay(map: &mut MacroMap) {
    let clay = map.add_strata(Strata::new(&[(SoilKind::Clay, 3 * PER_METER)]));
    let loam = map.node(0, 0);
    let mut tile = MacroTile::filled(loam);
    for i in (0..kn_terrain_world::MACRO_CELLS_PER_TILE).filter(|i| (CLAY[0]..CLAY[1]).contains(&(2.0 * f64_of(*i)))) {
        for j in 0..kn_terrain_world::MACRO_CELLS_PER_TILE {
            if let Some(cell) = tile.cell_mut(i, j) {
                *cell = MacroCell { strata: clay, ..loam };
            }
        }
    }
    map.set_tile(0, 0, tile);
}

/// A wheel's body with its tyre's free radius and width, m.
pub type Round = (BodyId, [f64; 2]);

/// What a tractor showed after its last step: its frame's centre and its speed along its heading, m/s; its plough's
/// draft, N; whether it is ploughing; and for each tyre (rear left, rear right, front left, front right) its thrust
/// along its heading, its load and its compaction resistance, N, its sinkage, m, and its slip.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Reading {
    /// The frame's centre.
    pub at: DVec3,
    /// Its speed along its heading.
    pub speed: f64,
    /// The plough's draft.
    pub draft: f64,
    /// Whether it is on a straight, its plough in.
    pub working: bool,
    /// How far the hitch stands raised from the plough's working place, rad.
    pub raised: f64,
    /// The plough's frame's centre.
    pub plough: DVec3,
    /// What the plough's heels carry, N.
    pub heels: f64,
    /// The drag of the heels' landsides along the furrow floor, N.
    pub drag: f64,
    /// The lift's push on the hinge, N·m.
    pub lift: f64,
    /// Where the driver has set the lift's lever for work, rad raised.
    pub lever: f64,
    /// The bodies' mean depth, m.
    pub depth: f64,
    /// The pull its links' pins feel, N, and what the driver has set where the lift follows it.
    pub pull: (f64, Option<f64>),
    /// How far the tractor's nose stands up, rad.
    pub pitch: f64,
    /// Each tyre's thrust.
    pub thrust: Vec<f64>,
    /// Each tyre's load.
    pub loads: Vec<f64>,
    /// Each tyre's compaction resistance.
    pub resist: Vec<f64>,
    /// Each tyre's sinkage.
    pub sinkage: Vec<f64>,
    /// Each wheel's slip.
    pub slip: Vec<f64>,
    /// What its engine and its axles were doing, where it has them.
    pub power: Option<Power>,
    /// Its plough's legs, from the first, where its bodies hang on legs of their own.
    pub legs: Vec<LegReading>,
    /// Its harrow's gangs, front left, front right, rear left and rear right, where it has one.
    pub gangs: Vec<GangReading>,
    /// How far back the most worn of its shares has gone, m.
    pub worn: f64,
}

/// One of its plough's legs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LegReading {
    /// How far it has swung back, rad.
    pub swung: f64,
    /// How often it has let go.
    pub trips: u32,
    /// Whether its bolt is in two.
    pub snapped: bool,
}

/// One of a harrow's gangs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GangReading {
    /// How deep its discs stand, m.
    pub depth: f64,
    /// How fast it turns, rad/s.
    pub turns: f64,
    /// What it draws back with, N.
    pub draft: f64,
}

/// What stands on a tractor's hitch.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Implement {
    /// A six-furrow mouldboard plough.
    #[default]
    Plough,
    /// A tandem disc harrow of 24 discs, 2.8 m wide.
    Harrow,
}

/// What a tractor is built with.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Fitted {
    /// Its tyres' gauge pressure, bar; their placards' where none is given.
    pub bar: Option<f64>,
    /// Whether its own engine drives it, or ideal drives.
    pub powered: bool,
    /// What stands on its hitch.
    pub implement: Implement,
    /// What holds its plough's legs; bodies fast to the frame, and shares that never wear, for none.
    pub guard: Option<Guard>,
}

/// What is asked of a tractor from outside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Asks {
    /// Its lift to follow something else.
    Follow(Holds),
    /// This share of the gas in its legs' accumulators let out.
    Leak(f64),
    /// This much worn off its shares, m.
    Wear(Meters),
    /// The bearing of its harrow's first gang, front left, seized.
    Seize,
}

/// What a tractor shows the scene: its tyres' time, ns, summed, and its reading.
#[derive(Debug, Default)]
pub struct Gauge {
    clock: AtomicU64,
    reading: Mutex<Reading>,
    /// What has been asked of it, until it has done it.
    asks: Mutex<Vec<Asks>>,
    /// Its wheels' bodies, each with its tyre's free radius and width, m.
    wheels: OnceLock<Vec<Round>>,
    /// Its frame.
    frame: OnceLock<BodyId>,
}

impl Gauge {
    pub(super) fn add(&self, start: Instant) {
        let ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        self.clock.fetch_add(ns, Ordering::Relaxed);
    }

    pub(super) fn set(&self, reading: Reading) {
        *self.reading.lock().unwrap_or_else(PoisonError::into_inner) = reading;
    }

    pub(super) fn name(&self, frame: BodyId, wheels: Vec<Round>) {
        let _ = (self.frame.set(frame), self.wheels.set(wheels));
    }

    /// Asks it for something from the next step.
    pub(crate) fn ask(&self, asks: Asks) {
        self.asks.lock().unwrap_or_else(PoisonError::into_inner).push(asks);
    }

    /// What has been asked of it since the last step.
    pub(super) fn asked(&self) -> Vec<Asks> {
        std::mem::take(&mut *self.asks.lock().unwrap_or_else(PoisonError::into_inner))
    }

    pub(crate) fn reading(&self) -> Reading {
        self.reading.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }
}

/// The tractor numbered `id` working the strip along `middle`, `fitted` as it says; and its gauge.
pub(crate) fn tractor_on(world: &mut World, id: u32, middle: f64, fitted: &Fitted) -> Option<(Tractor, Arc<Gauge>)> {
    let gauge = Arc::new(Gauge::default());
    let path = path(&tractor(), middle, STRIP, inner());
    let t = Tractor::new(world, id, (path, fitted), Arc::clone(&gauge))?;
    Some((if fitted.powered { t.powered(world, id)? } else { t }, gauge))
}

/// C4 at scale `k`: `k` of T4's fields, each with its four tractors.
pub struct Scene {
    /// The site: the world, the terrain and the tractors.
    pub site: Site,
    gauges: Vec<Arc<Gauge>>,
}

impl Scene {
    /// `k` fields; `None` where a tractor cannot be built.
    #[must_use]
    pub fn new(k: u32) -> Option<Self> {
        Self::with(k, &[0, 2, 3, 5])
    }

    /// `k` fields with tractors on the strips `strips` of each (T4's tractors work strips 0, 2, 3 and 5).
    #[must_use]
    pub fn with(k: u32, strips: &[u32]) -> Option<Self> {
        Self::built(k, strips, &Fitted::default(), Field::Loam)
    }

    /// [`Scene::with`], each tractor driven by its own engine through its driveline (`crate::machines::powertrain`).
    #[must_use]
    pub fn powered(k: u32, strips: &[u32]) -> Option<Self> {
        Self::built(k, strips, &Fitted { powered: true, ..Fitted::default() }, Field::Loam)
    }

    /// [`Scene::with`], its tractors' tyres at `bar` gauge where one is given.
    #[must_use]
    pub fn aired(k: u32, strips: &[u32], bar: Option<f64>) -> Option<Self> {
        Self::built(k, strips, &Fitted { bar, ..Fitted::default() }, Field::Loam)
    }

    /// [`Scene::aired`], with a band of clay across the field ([`CLAY`]) that is harder to plough than its loam.
    #[must_use]
    pub fn banded(k: u32, strips: &[u32], bar: Option<f64>) -> Option<Self> {
        Self::built(k, strips, &Fitted { bar, ..Fitted::default() }, Field::Banded)
    }

    /// [`Scene::with`] on one field, its tractors `fitted` as it says.
    #[must_use]
    pub fn fitted(strips: &[u32], fitted: &Fitted) -> Option<Self> {
        Self::built(1, strips, fitted, Field::Loam)
    }

    /// [`Scene::aired`] on a field with stones in it ([`STONES`]), its ploughs' bodies on legs held by `guard`, their shares wearing.
    #[must_use]
    pub fn stony(strips: &[u32], bar: Option<f64>, guard: Guard) -> Option<Self> {
        Self::built(1, strips, &Fitted { bar, guard: Some(guard), ..Fitted::default() }, Field::Stony)
    }

    /// Puts every tractor's lift to following `holds`.
    pub fn follow(&self, holds: Holds) {
        self.ask(Asks::Follow(holds));
    }

    /// Asks every tractor for something.
    pub fn ask(&self, asks: Asks) {
        for g in &self.gauges {
            g.ask(asks);
        }
    }

    fn built(k: u32, strips: &[u32], fitted: &Fitted, field: Field) -> Option<Self> {
        let m = |x: i64| x * PER_METER;
        // A till, loam all the way down, is where the stones are.
        let top = if field == Field::Stony { m(3) } else { m(3) / 10 };
        let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, top), (SoilKind::Clay, m(3))]));
        if field == Field::Banded {
            lay_clay(&mut map);
        }
        let mut world = World::new(Settings::default());
        let (mut machines, mut gauges): (Vec<Box<dyn Machine>>, _) = (Vec::new(), Vec::new());
        let mut id = 1u32;
        let fields: Vec<f64> = (0..k.max(1)).map(|f| FIELD * f64::from(f)).collect();
        for z0 in &fields {
            for j in strips.iter().filter(|j| **j < STRIPS) {
                let middle = z0 + STRIP * (f64::from(*j) + 0.5);
                let (t, gauge) = tractor_on(&mut world, id, middle, fitted)?;
                machines.push(Box::new(t));
                gauges.push(gauge);
                id += 1;
            }
        }
        let mut terrain = Terrain::new(map);
        let pressed: Vec<(f64, f64)> = fields.iter().map(|z| (*z, FIELD)).collect();
        press_fields(&mut terrain, &pressed);
        let site = Site::new(world, terrain, Weather::default(), machines);
        let site = if field == Field::Stony {
            site.stony(Boulders::new(TILL, 5, vec![(SoilKind::Loam, STONES)]))
        } else {
            site
        };
        Some(Self { site, gauges })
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

    /// Every tractor's wheels' bodies, each with its tyre's free radius and width, m.
    #[must_use]
    pub fn wheels(&self) -> Vec<Round> {
        self.gauges.iter().filter_map(|g| g.wheels.get()).flatten().copied().collect()
    }

    /// Every tractor's frame, with its wheels as [`Scene::wheels`] has them, the rear ones first.
    #[must_use]
    pub fn tractors(&self) -> Vec<(BodyId, Vec<Round>)> {
        self.gauges.iter().filter_map(|g| Some((*g.frame.get()?, g.wheels.get()?.clone()))).collect()
    }

    /// What each tractor showed after the last step.
    #[must_use]
    pub fn readings(&self) -> Vec<Reading> {
        self.gauges.iter().map(|g| g.reading()).collect()
    }
}

/// C4 at scale `k` (`Scene::new`).
#[must_use]
pub fn scene(k: u32) -> Option<Scene> {
    Scene::new(k)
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

/// C4 saved after `before` frames and read back into a fresh scene, then run `after` more ([`crate::save::go_on`]).
/// `None` if the scene cannot be built.
#[must_use]
pub fn round_trip(k: u32, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    Some(go_on(Scene::new(k)?.site, Scene::new(k)?.site, before, after))
}

/// The site's hash after `frames` frames of `k` fields on the pool's threads, and on a pool of one thread.
#[must_use]
pub fn determinism(k: u32, frames: u32) -> (Option<u64>, Option<u64>) {
    let run = || {
        let mut scene = Scene::new(k)?;
        for _ in 0..frames {
            let _ = scene.frame();
        }
        Some(scene.site.hash())
    };
    let wide = run();
    let one = rayon::ThreadPoolBuilder::new().num_threads(1).build().ok().and_then(|pool| pool.install(run));
    (wide, one)
}
