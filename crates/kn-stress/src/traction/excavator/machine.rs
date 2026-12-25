//! The excavator's tracked carrier, its build on T1's trench, and the scene of `k` of them.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalRowId, Pose, Settings, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_world::{MacroMap, World as Ground};
use kn_track::shoe::Plate;
use kn_units::Meters;

use crate::Hasher;
use crate::save::part;
use crate::seen::{Moving, Piece};
use crate::terrain::dozer::wrap;
use crate::terrain::trench::{Carrier, STAND, carried, ground, over, pit};
use crate::terrain::{Machine, Site};
use crate::traction::crawler::{Spec, Undercarriage, body, box_inertia, set_down};

/// The machine's mass, kg; its bucket's, a 1 m³ digging bucket's, and each sprocket's. A 20 t class crawler
/// excavator: its upper works, boom and arm are the carrier's mass here, the arm itself massless.
pub(in crate::traction) const MASS: f64 = 20_000.0;
const BUCKET: f64 = 800.0;
const SPROCKET: f64 = 300.0;
/// The carrier's box: 4.5 m long, 1.2 m tall, 2.9 m wide.
pub(crate) const HULL: DVec3 = DVec3::new(4.5, 1.2, 2.9);
/// How far under its middle what is drawn of it stands, m ([`over`]).
pub(crate) const LOWER: f64 = 0.4;
/// Each track: nine road-wheel stations over 3.65 m on the ground, 1.2 m either side of the middle, 0.6 m shoes with
/// triple grousers 26 mm tall at 0.19 m pitch: about 45 kPa under the 20 t, as a 20 t excavator on 600 mm shoes
/// carries 40-50 kPa (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 5). Its sprocket of 0.35 m pitch radius
/// at the rear; the stations 0.3 m under the carrier's bottom.
pub(crate) const SPEC: Spec = Spec {
    stations: 9,
    run: 3.65,
    radius: 0.35,
    sprocket: SPROCKET,
    drop: 0.3,
    gauge: 1.2,
    plate: Plate {
        width: Meters::new(0.6),
        pitch: Meters::new(0.19),
        grouser: Meters::new(0.026),
        rigid_friction: 0.5,
    },
    motor: 1.0e6,
};
/// How fast it closes on where it should stand, 1/s, and its speed and turning rate at most, m/s and rad/s.
const CLOSE: f64 = 2.0;
const TRAVEL: f64 = 0.5;
const TURN: f64 = 0.2;
/// The arm's acceleration at most, m/s²: its pumps' flow brings the lip to its 2 m/s in the air over a second and
/// stops it as smoothly, where an ideal drive starts and stops it within a step; on this machine, an ideal drive's
/// start would throw 800 kg at 2 m/s onto the carrier in 4 ms, 380 kN at 7 m out, and rock it into the soil.
const ARM: f64 = 2.0;
/// How near its target the bucket's lip counts as there, m: within a millimetre, as its operator places it on a
/// machine that moves a little under its arm, where T1's ideal carrier stands still and its lip arrives exactly.
const REACH: f64 = 1e-3;
/// Trenches apart at scale `k`, m: T1's.
const SPACING: f64 = 12.0;

/// Where an excavator's carrier stands, as the scene reads it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stand {
    /// The carrier's centre.
    pub at: DVec3,
    /// Its tilt from level, rad.
    pub tilt: f64,
    /// The stations' mean sinkage under the virgin ground, m: the ruts they leave.
    pub sinkage: f64,
    /// Each station's bottom's height, m (under the ground's level by its sinkage, loaded): the left track's rear to
    /// front, then the right's.
    pub bottoms: Vec<f64>,
    /// Each station's place along the carrier from its centre, m.
    pub along: Vec<f64>,
    /// Each station's load, N.
    pub loads: Vec<f64>,
    /// The bucket's centre.
    pub bucket: DVec3,
    /// Whether the hand that set it down has let go.
    pub down: bool,
    /// The force and the moment the arm puts on the bucket, N and N m (the carrier bears their reverse, through the
    /// bucket's centre), over the last substep.
    pub held: (DVec3, DVec3),
}

/// What a carrier shows the scene: its tracks' time, ns, summed, and where it stood after its last step.
#[derive(Debug, Default)]
pub(crate) struct Gauge {
    clock: AtomicU64,
    stand: Mutex<Stand>,
}

impl Gauge {
    fn add(&self, start: Instant) {
        let ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        self.clock.fetch_add(ns, Ordering::Relaxed);
    }

    /// Its tracks' time so far, ns.
    pub(crate) fn nanos(&self) -> u64 {
        self.clock.load(Ordering::Relaxed)
    }

    fn stand(&self) -> Stand {
        self.stand.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }
}

/// The carrier on its own tracks.
#[derive(serde::Serialize, serde::Deserialize)]
struct Tracked {
    hull: BodyId,
    tracks: Undercarriage,
    #[serde(skip)]
    gauge: Arc<Gauge>,
    /// The lip's velocity asked last step.
    lip: DVec3,
    /// The bucket it carries, and its drive rows, once built.
    bucket: Option<BodyId>,
    drive: Option<[ExternalRowId; 6]>,
}

impl Tracked {
    /// The force and the moment the bucket's drive rows put on the bucket over the last substep, N and N m; the hull
    /// bears their reverse, through the bucket's centre.
    fn held(&self, world: &World) -> (DVec3, DVec3) {
        let Some(drive) = self.drive else { return (DVec3::ZERO, DVec3::ZERO) };
        let axes = [DVec3::X, DVec3::Y, DVec3::Z, DVec3::X, DVec3::Y, DVec3::Z];
        let mut out = [DVec3::ZERO; 2];
        for (k, (row, axis)) in drive.iter().zip(axes).enumerate() {
            let f = world.external_row_force(*row).unwrap_or(0.0);
            if let Some(slot) = out.get_mut(k / 3) {
                *slot += axis * f;
            }
        }
        let [force, moment] = out;
        (force, moment)
    }
}

impl Carrier for Tracked {
    fn prepare(&mut self, world: &mut World, ground: &Ground, x: f64) {
        if let Some(pose) = world.pose(self.hull) {
            let f = pose.transform_point(DVec3::X) - pose.position;
            let heading = libm::atan2(-f.z, f.x);
            let speed = ((x - pose.position.x) * CLOSE).clamp(-TRAVEL, TRAVEL);
            let yaw = (-wrap(heading) * CLOSE).clamp(-TURN, TURN);
            self.tracks.steer(world, speed, yaw);
        }
        let start = Instant::now();
        self.tracks.prepare(world, ground);
        self.gauge.add(start);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        let start = Instant::now();
        self.tracks.commits(world, ground, out);
        self.gauge.add(start);
        if let Some(pose) = world.pose(self.hull) {
            let up = pose.rotation * DVec3::Y;
            let stand = Stand {
                at: pose.position,
                tilt: libm::acos(up.y.clamp(-1.0, 1.0)),
                sinkage: self.tracks.sinkage(),
                bottoms: self.tracks.bottoms(world),
                along: self.tracks.feet().iter().map(|f| f.x).collect(),
                loads: self.tracks.loads(),
                bucket: self.bucket.and_then(|b| world.pose(b)).map_or(DVec3::ZERO, |p| p.position),
                down: self.tracks.down(),
                held: self.held(world),
            };
            *self.gauge.stand.lock().unwrap_or_else(PoisonError::into_inner) = stand;
        }
    }

    fn holds(&self) -> Option<BodyId> {
        Some(self.hull)
    }

    fn carry(&mut self, bucket: BodyId, drive: [ExternalRowId; 6]) {
        self.bucket = Some(bucket);
        self.drive = Some(drive);
    }

    fn arm(&mut self, to: DVec3, speed: f64, h: f64) -> DVec3 {
        let d = to.length();
        let want = to.normalize_or_zero() * speed.min(libm::sqrt(2.0 * ARM * d)).min(d / h);
        let change = want - self.lip;
        self.lip += change.clamp_length_max(ARM * h);
        self.lip
    }

    fn reach(&self) -> f64 {
        REACH
    }

    fn show(&self, world: &World, out: &mut Moving) {
        out.tracks.push(self.tracks.seen(world));
        // Its box is its upper works' mass over the tracks, and its arm has none: they are drawn as such a machine's stand.
        if let Some((hull, bucket)) = world.pose(self.hull).zip(self.bucket.and_then(|b| world.pose(b))) {
            let stand = hull.compose(&Pose::at(DVec3::Y * -LOWER));
            out.blocks(&stand, &[(Piece::Painted, [3.6, 0.6, 1.7], [0.0, 0.12, 0.0])]);
            over(&stand, &bucket, out);
            out.clad.push(self.hull);
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "an excavator's tracked carrier")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let gauge = Arc::clone(&self.gauge);
        *self = Self { gauge, ..part::read(bytes, "an excavator's tracked carrier")? };
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        for v in self.lip.to_array() {
            h.f64(v);
        }
    }
}

/// One excavator on the trench along `line` of `map`, numbered `id`, its carrier set down ahead of the first
/// segment's face; its gauge, and its hull.
pub(crate) fn excavator(
    world: &mut World,
    map: &MacroMap,
    (id, line): (u32, f64),
) -> Option<(Box<dyn Machine>, Arc<Gauge>, BodyId)> {
    let gauge = Arc::new(Gauge::default());
    let shared = Arc::clone(&gauge);
    let mut stands_on = None;
    let build = |world: &mut World| -> Option<Box<dyn Carrier>> {
        let pose = set_down(map, (STAND, line), &SPEC.feet(HULL.y))?;
        let m = MASS - BUCKET - 2.0 * SPROCKET;
        let hull = body(world, (m, HULL), box_inertia(m, HULL), pose, id)?;
        stands_on = Some(hull);
        let tracks = Undercarriage::new(world, (hull, pose, HULL.y), (SPEC, weight(world)), id)?;
        Some(Box::new(Tracked { hull, tracks, gauge: shared, lip: DVec3::ZERO, bucket: None, drive: None }))
    };
    let dig = carried(world, (id, line, BUCKET), build)?;
    Some((Box::new(dig), gauge, stands_on?))
}

/// C2's excavators at scale `k` on T1's ground, each behind its starting pit, as a terrain site, with the gauges they
/// show.
pub struct Scene {
    /// The site: the world, the terrain and the excavators.
    pub site: Site,
    gauges: Vec<Arc<Gauge>>,
}

impl Scene {
    /// `k` excavators in trenches 12 m apart; `None` where one cannot be built.
    #[must_use]
    pub fn new(k: u32) -> Option<Self> {
        let mut world = World::new(Settings::default());
        // Each machine on the solver that fits it (decision §1467).
        world.set_machine_solver(true);
        let lines: Vec<f64> = (0..k.max(1)).map(|j| SPACING * f64::from(j)).collect();
        let map = ground();
        let mut terrain = Terrain::new(map.clone());
        pit(&mut terrain, &lines);
        let (mut machines, mut gauges) = (Vec::new(), Vec::new());
        for (id, line) in (1u32..).zip(&lines) {
            let (m, g, _) = excavator(&mut world, &map, (id, *line))?;
            machines.push(m);
            gauges.push(g);
        }
        let site = Site::new(world, terrain, Weather::default(), machines);
        Some(Self { site, gauges })
    }

    /// One 60 fps frame of four steps: its wall time, ms, the whole and the tracks' share.
    pub fn frame(&mut self) -> (f64, f64) {
        let before: u64 = self.gauges.iter().map(|g| g.clock.load(Ordering::Relaxed)).sum();
        let start = Instant::now();
        let _ = self.site.frame();
        let total = start.elapsed().as_secs_f64() * 1e3;
        let after: u64 = self.gauges.iter().map(|g| g.clock.load(Ordering::Relaxed)).sum();
        (total, u32::try_from(after.saturating_sub(before) / 1000).map_or(f64::MAX, f64::from) / 1e3)
    }

    /// Where each carrier stood after the last step.
    #[must_use]
    pub fn stands(&self) -> Vec<Stand> {
        self.gauges.iter().map(|g| g.stand()).collect()
    }
}

/// The site's hash after `frames` frames of `k` excavators on the pool's threads, and on a pool of one thread.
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

/// `k` excavators' scene (`Scene::new`).
#[must_use]
pub fn scene(k: u32) -> Option<Scene> {
    Scene::new(k)
}

/// The machine's weight, N.
fn weight(world: &World) -> f64 {
    MASS * world.settings().gravity.length()
}
