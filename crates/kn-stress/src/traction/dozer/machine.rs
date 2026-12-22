//! The dozer: its hull, its tracks and its blade, as a machine of the terrain's site.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use kn_couple_terrain::Blade;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::Ledger;
use kn_terrain_world::{MacroMap, World as Ground};
use kn_track::shoe::Plate;
use kn_units::{Meters, Radians};

use super::route::Route;
use crate::Hasher;
use crate::machines::hydrostat::{Hydro, Hydrostat};
use crate::save::part;
use crate::seen::Moving;
use crate::terrain::dozer::{GAUGE, HEIGHT, HULL, RAKE, SPACING, WIDTH, ground, heap};
use crate::terrain::{Machine, Site};
use crate::traction::crawler::{Spec, Undercarriage, body, box_inertia, set_down};

/// The machine's mass, kg, and each sprocket's: a 40 t crawler dozer, T3's.
pub(in crate::traction) const MASS: f64 = 40_000.0;
const SPROCKET: f64 = 400.0;
/// Each track: eight road-wheel stations over 3.22 m on the ground, T3's (about 100 kPa under the 40 t: a crawler dozer
/// of this weight carries 60-110 kPa; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 5), its sprocket of
/// 0.4 m pitch radius at the rear. The stations stand 0.35 m under the hull's bottom.
const STATIONS: u32 = 8;
const RUN: f64 = 3.22;
const RADIUS: f64 = 0.4;
const DROP: f64 = 0.35;
/// The shoes: 0.6 m wide, 0.2 m pitch, single grousers 65 mm tall, steel on paving at 0.5 (`tracks.md` §4.2).
const PLATE: Plate =
    Plate { width: Meters::new(0.6), pitch: Meters::new(0.2), grouser: Meters::new(0.065), rigid_friction: 0.5 };
/// The sprocket motors' stiffness, N m s/rad: a hydrostatic drive holding its speed.
const MOTOR: f64 = 2.0e6;
/// The undercarriage they make.
pub(in crate::traction) const SPEC: Spec = Spec {
    stations: STATIONS,
    run: RUN,
    radius: RADIUS,
    sprocket: SPROCKET,
    drop: DROP,
    gauge: GAUGE,
    plate: PLATE,
    motor: MOTOR,
};
/// The blade's edge 0.6 m ahead of the hull, carried 15 cm above the stations' bottom: over the tracks' sinkage, the
/// height an operator carries a blade at to push a heap over firm ground rather than cut it.
const EDGE: DVec3 = DVec3::new(3.1, -0.5 * HULL.y - DROP + 0.15, 0.0);

/// One dozer.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Dozer {
    body: BodyId,
    blade: Blade,
    /// Its tracks.
    tracks: Undercarriage,
    route: Route,
    /// Its engine and hydrostatic drive, saved on their own; where it has none, a stiff motor turns each sprocket.
    #[serde(skip)]
    power: Option<Hydrostat>,
    /// What it shows the scene's reader.
    #[serde(skip)]
    gauge: Arc<Gauge>,
}

/// What a dozer shows the scene that reads it: the time its tracks' rows and ruts took, ns, summed, and its reading
/// after its last step.
#[derive(Debug, Default)]
pub struct Gauge {
    clock: AtomicU64,
    reading: Mutex<Reading>,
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

    fn add(&self, start: Instant) {
        let ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        self.clock.fetch_add(ns, Ordering::Relaxed);
    }
}

/// What a dozer is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// What its engine and its drive were doing, where it has them.
    pub power: Option<Hydro>,
    /// The leg under way.
    pub leg: u32,
    /// Where the hull is.
    pub at: DVec3,
    /// The blade's push, N.
    pub push: f64,
    /// The stations' mean sinkage under the virgin ground, m.
    pub sinkage: f64,
}

impl Dozer {
    /// What it is doing now.
    fn reading(&self, world: &World) -> Reading {
        Reading {
            leg: self.route.leg,
            at: world.pose(self.body).map_or(DVec3::ZERO, |p| p.position),
            push: self.blade.push(),
            sinkage: self.tracks.sinkage(),
            power: self.power.as_ref().map(|p| p.read(world)),
        }
    }

    /// Sets each sprocket's motor toward the speed and yaw rate its operator asks for.
    fn steer(&mut self, world: &mut World) {
        let Some(pose) = world.pose(self.body) else { return };
        let f = pose.transform_point(DVec3::X) - pose.position;
        let heading = libm::atan2(-f.z, f.x);
        let h = world.settings().step.value();
        let ask = self.route.ask(pose.position, heading, h);
        match &mut self.power {
            Some(p) => p.before(world, self.tracks.rates(ask.speed, ask.yaw), h),
            None => self.tracks.steer(world, ask.speed, ask.yaw),
        }
    }
}

impl Machine for Dozer {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        self.steer(world);
        let start = Instant::now();
        self.tracks.prepare(world, ground);
        self.gauge.add(start);
        let _ = if self.route.pushing() { self.blade.prepare(world, ground) } else { self.blade.raise(world) };
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.blade.commits(world, ground));
        let mut ruts = Vec::new();
        let start = Instant::now();
        self.tracks.commits(world, ground, &mut ruts);
        self.gauge.add(start);
        out.extend(ruts);
        let h = world.settings().step.value();
        if let Some(p) = &mut self.power {
            p.after(world, h);
        }
        let reading = self.reading(world);
        *self.gauge.reading.lock().unwrap_or_else(PoisonError::into_inner) = reading;
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.blade.id() && self.blade.fill(soil)
    }

    fn carried(&self) -> Ledger {
        *self.blade.held()
    }

    fn describe(&self) -> String {
        format!("leg {} way {:+.0} push {:.0} kN", self.route.leg, self.route.way, self.blade.push() / 1e3)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        let power = self.power.as_ref().map(Hydrostat::save).transpose()?;
        part::write(&(self, power), "a dozer")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let gauge = Arc::clone(&self.gauge);
        let (kept, saved): (Self, Option<Vec<u8>>) = part::read(bytes, "a dozer")?;
        let mut power = self.power.take();
        if let (Some(p), Some(bytes)) = (&mut power, saved) {
            p.load(&bytes)?;
        }
        *self = Self { gauge, power, ..kept };
        Ok(())
    }

    fn show(&self, world: &World, out: &mut Moving) {
        out.tracks.push(self.tracks.seen(world));
    }

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.route.leg));
        h.f64(self.route.way);
        h.f64(self.route.anchor);
        h.f64(self.route.speed);
        h.f64(self.route.crept);
    }
}

/// One dozer in the lane along `line`, numbered `id`, its hull's centre at x = 0, set down on `map`'s ground as it
/// lies under its stations (the plane fitted to the ground under them, its stations just clear of it); the gauge it
/// shows its reader, and its hull. `powered`, its engine drives it through its hydrostatic transmission.
pub(crate) fn dozer(
    world: &mut World,
    map: &MacroMap,
    (id, powered): (u32, bool),
    line: f64,
) -> Option<(Dozer, Arc<Gauge>, BodyId)> {
    let pose = set_down(map, (0.0, line), &SPEC.feet(HULL.y))?;
    let m = MASS - 2.0 * SPROCKET;
    let hull = body(world, (m, HULL), box_inertia(m, HULL), pose, id)?;
    let half = DVec3::Z * (0.5 * WIDTH);
    let blade = Blade::new(
        world,
        (hull, id * 10),
        [EDGE - half, EDGE + half],
        Radians::new(RAKE.to_radians()),
        Meters::new(HEIGHT),
    )
    .ok()?;
    let tracks = Undercarriage::new(world, (hull, pose, HULL.y), (SPEC, weight(world)), id)?;
    let gauge = Arc::new(Gauge::default());
    let power = if powered { Some(Hydrostat::new(world, (hull, id), tracks.hubs())?) } else { None };
    let dozer = Dozer { body: hull, blade, tracks, power, route: Route::new(line), gauge: Arc::clone(&gauge) };
    Some((dozer, gauge, hull))
}

/// C2's dozers at scale `k` on T3's ground and heaps, as a terrain site, with the gauges they show.
pub struct Scene {
    /// The site: the world, the terrain and the dozers.
    pub site: Site,
    gauges: Vec<Arc<Gauge>>,
}

impl Scene {
    /// `k` dozers in lanes 24 m apart, each before its heap; `None` where one cannot be built.
    #[must_use]
    pub fn new(k: u32) -> Option<Self> {
        Self::built(k, false)
    }

    /// [`Self::new`], each dozer driven by its own engine (`crate::machines::hydrostat`).
    #[must_use]
    pub fn powered(k: u32) -> Option<Self> {
        Self::built(k, true)
    }

    fn built(k: u32, powered: bool) -> Option<Self> {
        let mut world = World::new(Settings::default());
        let lines: Vec<f64> = (0..k.max(1)).map(|j| SPACING * f64::from(j)).collect();
        let map = ground();
        let mut machines: Vec<Box<dyn Machine>> = Vec::new();
        let mut gauges = Vec::new();
        for (id, line) in (1u32..).zip(&lines) {
            let (d, g, _) = dozer(&mut world, &map, (id, powered), *line)?;
            machines.push(Box::new(d));
            gauges.push(g);
        }
        let mut terrain = Terrain::new(map);
        let placed = heap(&mut terrain, &lines);
        let site = Site::new(world, terrain, Weather::default(), machines).with_placed(placed);
        Some(Self { site, gauges })
    }

    /// One 60 fps frame of four steps: its wall time, ms, the whole and the tracks' share.
    pub fn frame(&mut self) -> (f64, f64) {
        let before: u64 = self.gauges.iter().map(|g| g.nanos()).sum();
        let start = Instant::now();
        let _ = self.site.frame();
        let total = start.elapsed().as_secs_f64() * 1e3;
        let after: u64 = self.gauges.iter().map(|g| g.nanos()).sum();
        (total, ns_ms(after.saturating_sub(before)))
    }

    /// Each dozer's reading after the last step.
    #[must_use]
    pub fn readings(&self) -> Vec<Reading> {
        self.gauges.iter().map(|g| g.reading()).collect()
    }
}

/// `k` dozers' scene (`Scene::new`).
#[must_use]
pub fn scene(k: u32) -> Option<Scene> {
    Scene::new(k)
}

/// Nanoseconds as milliseconds.
fn ns_ms(ns: u64) -> f64 {
    u32::try_from(ns / 1000).map_or(f64::MAX, f64::from) / 1e3
}

/// The machine's weight, N.
fn weight(world: &World) -> f64 {
    MASS * world.settings().gravity.length()
}
