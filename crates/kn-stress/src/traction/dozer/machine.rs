//! The dozer: its hull, its tracks and its blade, as a machine of the terrain's site.

use std::sync::Arc;
use std::time::Instant;

use kn_couple_terrain::{Blade, Shoe};
use kn_couple_traction::Laid;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Notes, Pose, Settings, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::Ledger;
use kn_terrain_world::{CellPos, MacroMap, UNIT, World as Ground};
use kn_track::shoe::Plate;
use kn_units::{Meters, Radians};

use super::cab::{Gauge, lifted};
use super::guide::{Guide, Guided};
use super::lift::{self, Lift};
use super::route::{ASIDE, DOWN, OVER, Route, Seen};
use crate::Hasher;
use crate::machines::hydrostat::{Hydro, Hydrostat, turning};
use crate::save::part;
use crate::seen::Moving;
use crate::terrain::dozer::{GAUGE, HEIGHT, HULL, RAKE, SPACING, WIDTH, ground, heap};
use crate::terrain::drawn;
use crate::terrain::halved::{self, Halved};
use crate::terrain::{Machine, Site};
use crate::traction::crawler::{Spec, Undercarriage, body, box_inertia, near, set_down};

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
/// How much of the soil that tracks have packed over the lane's ground he takes off at a pass, m.
const SHAVE: f64 = 0.1;
/// How long ahead its operator works the blade for, s: about what the rams take to follow his hand.
const AHEAD: f64 = 0.35;
/// The stations' bottom in the hull's frame, m, and the blade's edge there as it is built, 0.6 m ahead of the hull with
/// the blade down.
pub(super) const BASE: f64 = -0.5 * HULL.y - DROP;
pub(super) const EDGE: DVec3 = DVec3::new(3.1, BASE + DOWN, 0.0);

/// One dozer.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Dozer {
    body: BodyId,
    blade: Blade,
    /// The blade's underside, which the ground bears: it lifts the nose where the rams press it down.
    sole: Vec<Shoe>,
    /// Its blade's arms and rams.
    lift: Lift,
    /// Its tracks.
    tracks: Undercarriage,
    route: Route,
    /// The laser that can hold its blade to a grade, where the site has one, and the kicks its tripod has had.
    guide: Option<(Guide, u64)>,
    /// Its engine and hydrostatic drive, saved on their own; where it has none, a stiff motor turns each sprocket.
    #[serde(skip)]
    power: Option<Hydrostat>,
    /// What it shows the scene's reader.
    #[serde(skip)]
    gauge: Arc<Gauge>,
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
    /// The blade's push, N, and its edge over the tracks' bottom, m.
    pub push: f64,
    /// That edge.
    pub blade: f64,
    /// The stations' mean sinkage under the virgin ground, m.
    pub sinkage: f64,
    /// Its laser's guide, where the site has one, and where that's head and its receiver are.
    pub guide: Option<(Guided, [Pose; 2])>,
}

impl Dozer {
    /// Sets up a laser at `foot`, on the ground, and a receiver on a mast on its blade.
    pub(crate) fn with_laser(mut self, world: &mut World, foot: DVec3) -> Self {
        self.guide = Guide::new(world, foot, (self.lift.plate(), self.lift.edge())).map(|g| (g, 0));
        self
    }

    /// Lets the laser work the blade where it is switched on: where the blade was `held`, its edge at `edge`.
    fn follow(&mut self, world: &World, (held, edge): (f64, f64), h: f64) {
        let Some((guide, kicked)) = &mut self.guide else { return };
        let (on, kicks) = self.gauge.laser();
        let hand = self.gauge.hands().map_or(0.0, |h| h.blade);
        if kicks != *kicked {
            *kicked = kicks;
            guide.kick();
        }
        if on != guide.shows().on && !guide.switch(world, on) {
            self.gauge.guide(false);
        }
        if let Some(lever) = guide.step(world, &[self.body, self.lift.plate()], hand, h) {
            self.route.blade = lifted(held, lever, edge, h);
        }
    }

    /// What it is doing now.
    fn reading(&self, world: &World) -> Reading {
        Reading {
            leg: self.route.leg,
            at: world.pose(self.body).map_or(DVec3::ZERO, |p| p.position),
            push: self.blade.push(),
            blade: self.lift.height(world),
            sinkage: self.tracks.sinkage(),
            power: self.power.as_ref().map(|p| p.read(world)),
            guide: self.guide.as_ref().and_then(|(g, _)| Some((g.shows(), g.places(world)?))),
        }
    }

    /// Sets each sprocket's motor toward the speed and yaw rate its operator asks for, or the person who has his levers.
    fn steer(&mut self, world: &mut World, ground: &Ground) {
        let Some(seen) = self.seen(world, ground) else { return };
        let h = world.settings().step.value();
        let held = self.route.blade;
        let ask = match self.gauge.hands() {
            Some(hands) => hands.ask(&mut self.route, seen.blade, h),
            None => self.route.ask(&seen, h),
        };
        self.follow(world, (held, seen.blade), h);
        let oil = self.lift.work(world, self.route.blade);
        match &mut self.power {
            Some(p) => p.before(world, (self.tracks.rates(ask.speed, ask.yaw), oil), h),
            None => self.tracks.steer(world, ask.speed, ask.yaw),
        }
    }

    /// The machine as its operator has it under him.
    fn seen(&self, world: &World, ground: &Ground) -> Option<Seen> {
        let pose = world.pose(self.body)?;
        let ahead = pose.rotation * DVec3::X;
        let (velocity, turning_at) = world.velocity(self.body)?;
        let hubs = self.tracks.hubs();
        let turns: f64 = hubs.iter().map(|&hub| turning(world, hub).1).sum();
        Some(Seen {
            position: pose.position,
            heading: libm::atan2(-ahead.z, ahead.x),
            speed: velocity.dot(ahead),
            belts: -0.5 * turns * RADIUS,
            blade: self.lift.height(world),
            grade: grade(ground, soon(pose, velocity, turning_at)),
        })
    }
}

impl Halved for Dozer {
    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        let Self { tracks, blade, sole, gauge, .. } = self;
        let start = Instant::now();
        rayon::join(|| tracks.foresee(world, ground), || blade.foresee(world, ground));
        gauge.add(start);
        for pan in sole {
            if world.pose(pan.body()).is_some_and(|pose| near(ground, pose, pan)) {
                pan.foresee(world, ground);
            }
        }
        Notes::default()
    }

    fn set(&mut self, world: &mut World, ground: &Ground) {
        self.steer(world, ground);
        let start = Instant::now();
        self.tracks.prepare(world, ground);
        self.gauge.add(start);
        let _ = self.blade.prepare(world, ground);
        for pan in &mut self.sole {
            let Some(pose) = world.pose(pan.body()) else { continue };
            let _ = if near(ground, pose, pan) { pan.prepare(world, ground) } else { pan.lift(world) };
        }
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let mut out = self.blade.commits(world, ground);
        out.extend(self.sole.iter_mut().flat_map(|pan| pan.commits(world, ground)));
        let start = Instant::now();
        self.tracks.commits(world, ground, &mut out);
        self.gauge.add(start);
        out
    }

    fn rest(&mut self, world: &mut World, _: &Ground, _: &mut Vec<Commit>) {
        let h = world.settings().step.value();
        if let Some(p) = &mut self.power {
            p.after(world, h);
        }
        self.gauge.show(self.reading(world));
    }
}

impl Machine for Dozer {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn paved(&mut self, _: &mut World, laid: &Laid) {
        self.tracks.paved(laid);
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        halved::commits(self, world, ground, out);
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.blade.id() && self.blade.fill(soil)
    }

    fn carried(&self) -> Ledger {
        *self.blade.held()
    }

    fn describe(&self) -> String {
        let r = &self.route;
        let does = match r.leg {
            0 => "pushing",
            1 => "backing up",
            2..5 => "going round its heap",
            _ => "turning about",
        };
        format!("dozer: {does}, {:.0} kN on the blade", self.blade.push() / 1e3)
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
        out.clad.extend(self.power.as_ref().and_then(|p| p.hidden(world)));
        // The blade, its arms and its rams are bodies of their own; the hull is a box to the solver.
        if let Some(hull) = world.pose(self.body) {
            drawn::dozer(&hull, out);
            out.clad.push(self.body);
        }
    }

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.route.leg));
        h.f64(self.route.way);
        h.f64(self.route.anchor);
        h.f64(self.route.speed);
        h.f64(self.route.crept);
        h.f64(self.route.rise);
        h.f64(self.route.aside);
        h.f64(self.route.slice);
        h.f64(self.route.from);
    }
}

/// The `pose` of a hull that moves at `velocity` and turns at `turning`, [`AHEAD`] on: the operator feels his nose drop over
/// a crest and has the blade up before it is there.
fn soon(pose: Pose, velocity: DVec3, turning: DVec3) -> Pose {
    let turned = DQuat::from_scaled_axis(turning * AHEAD) * pose.rotation;
    Pose::new(pose.position + velocity * AHEAD, turned.normalize())
}

/// Where the operator wants the edge of a blade on a hull at `pose`, over the stations' bottom in its frame, m: just
/// over the lane's own ground, on its mean across the blade, under whatever of the heap lies there: he takes
/// the high spots off and fills the low ones, and what tracks have packed over the ground he shaves [`SHAVE`] of at a pass.
fn grade(ground: &Ground, pose: Pose) -> f64 {
    let across = (-4..=4).map(|k| {
        let p = pose.transform_point(DVec3::new(EDGE.x, 0.0, 0.125 * f64::from(k) * WIDTH));
        let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        let height = |units: i64| i32::try_from(units).map_or(0.0, f64::from) * UNIT.value();
        let firm = height(ground.solid_units(cell));
        let own = (firm - height(ground.fill_units(cell))).max(firm - SHAVE) + OVER;
        pose.inverse().transform_point(DVec3::new(p.x, own, p.z)).y - BASE
    });
    across.sum::<f64>() / 9.0
}

/// One dozer in the lane along `line`, numbered `id`, its hull's centre at x = 0 before its first bite, set down on `map`'s ground as it
/// lies under its stations (the plane fitted to the ground under them, its stations just clear of it); the gauge it
/// shows its reader, and its hull. `powered`, its engine drives it through its hydrostatic transmission.
pub(crate) fn dozer(
    world: &mut World,
    map: &MacroMap,
    (id, powered): (u32, bool),
    line: f64,
) -> Option<(Dozer, Arc<Gauge>, BodyId)> {
    let pose = set_down(map, (0.0, line + ASIDE), &SPEC.feet(HULL.y))?;
    let m = MASS - 2.0 * SPROCKET - lift::MASS;
    let hull = body(world, (m, HULL), box_inertia(m, HULL), pose, id)?;
    let (lift, plate, edge, rams) = Lift::new(world, (hull, id), pose, powered)?;
    let half = DVec3::Z * (0.5 * WIDTH);
    let (rake, height) = (Radians::new(RAKE.to_radians()), Meters::new(HEIGHT));
    let blade = Blade::new(world, (plate, id * 10), [edge - half, edge + half], rake, height).ok()?;
    let sole = lift::sole(world, (plate, id), edge)?;
    let tracks = Undercarriage::new(world, (hull, pose, HULL.y), (SPEC, weight(world)), id)?;
    let gauge = Arc::new(Gauge::default());
    let power = if powered { Some(Hydrostat::new(world, (hull, id), tracks.hubs(), &rams)?) } else { None };
    let route = Route::new(line);
    let dozer = Dozer { body: hull, blade, sole, lift, tracks, power, route, guide: None, gauge: Arc::clone(&gauge) };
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
        // Each machine on the solver that fits it (decision §1467).
        world.set_machine_solver(true);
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
