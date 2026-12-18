//! The dozer: its hull, its tracks and its blade, as a machine of the terrain's site.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use kn_couple_terrain::Blade;
use kn_couple_traction::{Gear, GroundTrack, Run, Track};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Settings, Shape, World,
};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::Ledger;
use kn_terrain_world::{CellPos, MacroMap, UNIT, World as Ground};
use kn_track::shoe::Plate;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Radians};

use super::route::Route;
use crate::Hasher;
use crate::terrain::dozer::{GAUGE, HEIGHT, HULL, RAKE, SPACING, WIDTH, f64_of, ground, heap};
use crate::terrain::{Machine, Site};

/// The machine's mass, kg, and each sprocket's: a 40 t crawler dozer, T3's.
const MASS: f64 = 40_000.0;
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
/// The blade's edge 0.6 m ahead of the hull, carried 15 cm above the stations' bottom: over the tracks' sinkage, the
/// height an operator carries a blade at to push a heap over firm ground rather than cut it.
const EDGE: DVec3 = DVec3::new(3.1, -0.5 * HULL.y - DROP + 0.15, 0.0);

/// One dozer.
pub struct Dozer {
    body: BodyId,
    blade: Blade,
    /// Its tracks, left (−z) then right.
    tracks: Vec<GroundTrack>,
    hubs: Vec<JointId>,
    route: Route,
    /// What it shows the scene's reader.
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
        let sunk: Vec<f64> = self.tracks.iter().flat_map(GroundTrack::sinkage).map(Meters::value).collect();
        let n = f64::from(u32::try_from(sunk.len()).unwrap_or(1).max(1));
        Reading {
            leg: self.route.leg,
            at: world.pose(self.body).map_or(DVec3::ZERO, |p| p.position),
            push: self.blade.push(),
            sinkage: sunk.iter().sum::<f64>() / n,
        }
    }

    /// Sets each sprocket's motor toward the speed and yaw rate its operator asks for.
    fn steer(&mut self, world: &mut World) {
        let Some(pose) = world.pose(self.body) else { return };
        let f = pose.transform_point(DVec3::X) - pose.position;
        let heading = libm::atan2(-f.z, f.x);
        let ask = self.route.ask(pose.position, heading, world.settings().step.value());
        for (hub, z) in self.hubs.iter().zip([-GAUGE, GAUGE]) {
            // The belt under a track at `z` runs back at the hull's speed there, `v + ω z`; the sprocket turns
            // against it.
            let rate = -(ask.speed + ask.yaw * z) / RADIUS;
            let drive = Drive::Torque {
                torque: NewtonMeters::new(MOTOR * rate),
                damping: NewtonMeterSecondsPerRadian::new(MOTOR),
            };
            world.set_joint_drive(*hub, drive);
        }
    }
}

impl Machine for Dozer {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        self.steer(world);
        let start = Instant::now();
        for t in &mut self.tracks {
            let _ = t.prepare(world, ground);
        }
        self.gauge.add(start);
        let _ = if self.route.pushing() { self.blade.prepare(world, ground) } else { self.blade.raise(world) };
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.blade.commits(world, ground));
        let mut ruts = Vec::new();
        let start = Instant::now();
        for t in &mut self.tracks {
            t.finish(world);
            ruts.extend(t.commits(world, ground));
        }
        self.gauge.add(start);
        out.extend(ruts);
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

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.route.leg));
        h.f64(self.route.way);
        h.f64(self.route.anchor);
        h.f64(self.route.speed);
        h.f64(self.route.crept);
    }
}

/// A body of `mass` and `size` with `inertia` about its centre at `pose`, in collision group `group`.
fn body(world: &mut World, (mass, size): (f64, DVec3), inertia: [f64; 3], pose: Pose, group: u32) -> Option<BodyId> {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let id = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).ok()?;
    world.set_group(id, group);
    Some(id)
}

/// One dozer in the lane along `line`, numbered `id`, its hull's centre at x = 0, set down on `map`'s ground as it
/// lies under its stations (the plane fitted to the ground under them, its stations just clear of it); and the gauge
/// it shows its reader.
fn dozer(world: &mut World, map: &MacroMap, id: u32, line: f64) -> Option<(Dozer, Arc<Gauge>)> {
    let bottom = -0.5 * HULL.y - DROP;
    let cell_length = RUN / f64::from(STATIONS);
    let along = |i: u32| -0.5 * RUN + (f64::from(i) + 0.5) * cell_length;
    let feet: Vec<DVec3> =
        [-GAUGE, GAUGE].into_iter().flat_map(|z| (0..STATIONS).map(move |i| DVec3::new(along(i), bottom, z))).collect();
    let (pose, _) = set_down(map, line, &feet)?;
    let m = MASS - 2.0 * SPROCKET;
    let (l, h, w) = (HULL.x, HULL.y, HULL.z);
    let inertia = [m * (h * h + w * w) / 12.0, m * (l * l + w * w) / 12.0, m * (l * l + h * h) / 12.0];
    let hull = body(world, (m, HULL), inertia, pose, id)?;
    let half = DVec3::Z * (0.5 * WIDTH);
    let blade = Blade::new(
        world,
        (hull, id * 10),
        [EDGE - half, EDGE + half],
        Radians::new(RAKE.to_radians()),
        Meters::new(HEIGHT),
    )
    .ok()?;
    let (mut tracks, mut hubs) = (Vec::new(), Vec::new());
    for (k, z) in (1u32..).zip([-GAUGE, GAUGE]) {
        let local = DVec3::new(-0.5 * RUN, bottom + RADIUS, z);
        let spin = 0.5 * SPROCKET * RADIUS * RADIUS;
        let sprocket = body(
            world,
            (SPROCKET, DVec3::new(0.8, 0.8, 0.3)),
            [spin; 3],
            Pose::new(pose.transform_point(local), pose.rotation),
            id,
        )?;
        let hinge = JointDesc::new(JointKind::Hinge { limits: None }, local, DVec3::ZERO, DVec3::Z);
        let hub = world.add_joint(hull, sprocket, &hinge).ok()?;
        let gear = Gear { frame: hull, heading: DVec3::X, sprocket, hub, axle: DVec3::Z, radius: Meters::new(RADIUS) };
        let stations = (0..STATIONS).map(|i| DVec3::new(along(i), bottom, z)).collect();
        let run = Run { stations, length: Meters::new(RUN), plate: PLATE };
        let track = Track::new(world, gear, &run).ok()?;
        tracks.push(GroundTrack::new(world, track, id * 10 + k).ok()?);
        hubs.push(hub);
    }
    let gauge = Arc::new(Gauge::default());
    let dozer = Dozer { body: hull, blade, tracks, hubs, route: Route::new(line), gauge: Arc::clone(&gauge) };
    Some((dozer, gauge))
}

/// The hull's pose at x = 0 in the lane along `line` that sets the stations at `feet` (in the hull's frame) down on
/// `map`'s ground: tilted to the least-squares plane through the ground's heights under them, and raised until the
/// lowest clears the ground by 2 cm; with that plane's unit normal.
fn set_down(map: &MacroMap, line: f64, feet: &[DVec3]) -> Option<(Pose, DVec3)> {
    let height = |x: f64, z: f64| {
        let c = CellPos::under(Meters::new(x), Meters::new(z));
        f64_of(map.height_units(c)) * UNIT.value()
    };
    let n = f64::from(u32::try_from(feet.len()).ok()?.max(1));
    let samples: Vec<(f64, f64, f64)> = feet.iter().map(|f| (f.x, f.z, height(f.x, line + f.z))).collect();
    let (mx, mz, mh) = samples.iter().fold((0.0, 0.0, 0.0), |s, p| (s.0 + p.0 / n, s.1 + p.1 / n, s.2 + p.2 / n));
    let moment = |pick: fn(&(f64, f64, f64)) -> f64, mean: f64| {
        let (num, den) = samples.iter().fold((0.0, 0.0), |(a, b), p| {
            let d = pick(p) - mean;
            (a + d * (p.2 - mh), b + d * d)
        });
        if den > 0.0 { num / den } else { 0.0 }
    };
    // The stations stand on a grid, so the plane's two slopes are fitted apart.
    let (slope_x, slope_z) = (moment(|p| p.0, mx), moment(|p| p.1, mz));
    let normal = DVec3::new(-slope_x, 1.0, -slope_z).normalize_or(DVec3::Y);
    let rotation = DQuat::from_rotation_arc(DVec3::Y, normal);
    let under = DVec3::new(0.0, mh - mx * slope_x - mz * slope_z, line);
    let mut pose = Pose::new(under - rotation * DVec3::new(0.0, feet.first()?.y, 0.0), rotation);
    let lift = feet
        .iter()
        .map(|f| {
            let p = pose.transform_point(*f);
            height(p.x, p.z) - p.y
        })
        .fold(f64::NEG_INFINITY, f64::max);
    pose.position.y += lift + 0.02;
    Some((pose, normal))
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
        let mut world = World::new(Settings::default());
        let lines: Vec<f64> = (0..k.max(1)).map(|j| SPACING * f64::from(j)).collect();
        let map = ground();
        let mut machines: Vec<Box<dyn Machine>> = Vec::new();
        let mut gauges = Vec::new();
        for (id, line) in (1u32..).zip(&lines) {
            let (d, g) = dozer(&mut world, &map, id, *line)?;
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
