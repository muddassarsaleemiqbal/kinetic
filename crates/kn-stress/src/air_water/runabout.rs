//! The planing boat (`air-water.md` §8.2, bench 3): an 8 m, 3 t deep-V held at speed by the tank's carriage, free to
//! rise and trim, on the planing lift its own hull has at the moment ([`HullBody::planing`]: Savitsky's lift, Martin's
//! unsteady strips, the added inertia it carries), over calm water or head waves; every bottom panel that strikes the
//! water is read for Wagner's slam pressure ([`kn_hydro::Slamming`]). On calm water the boat settles where Savitsky's
//! equilibrium ([`kn_hydro::planing::equilibrium`]) puts it, which the test holds. The same boat on a pair of surface-piercing foils
//! ([`Runabout::on_foils`], `kn_couple_air_water::Hydrofoil`) climbs out of the water on them as the carriage draws it faster.

use kn_couple_air_water::{Flown, Hold, HullBody, Hydrofoil, Plating, PlatingSpec, Swell};
use kn_flood::{Compartment, Flooding};
use kn_hydro::{Equilibrium, Foil, Planing, Sheet, Slamming};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    MetersPerSecondSquared, Radians,
};

use super::boat::{GRAVITY, SEA, water};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use super::shell::vee;

/// Its length, depth and chine beam, m.
pub(super) const SIZE: DVec3 = DVec3::new(8.0, 1.2, 2.2);
/// Its deadrise, rad (20°), mass, kg, and centre of mass forward of the transom, m.
pub(super) const HULL: (f64, f64, f64) = (0.349_065_85, 3_000.0, 3.0);
/// Its radius of gyration in pitch over its length.
const GYRATION: f64 = 0.25;
/// The carriage's speed, m/s, and how hard it holds it, 1/s.
const RUN: (f64, f64) = (15.0, 5.0);
/// The head waves' height, m, and length, m.
const WAVES: (f64, f64) = (0.4, 30.0);

/// Its bottom's aluminium plates' thickness and its frames' spacing, m.
const PLATED: (f64, f64) = (0.006, 0.20);

/// Its foils: each V's middle and its port tip from the centre of mass, m, its chord, m, and its incidence, rad; and their thickness over their
/// chord. Forward they carry two thirds of it.
const FOILS: [(DVec3, DVec3, f64, f64); 2] = [
    (DVec3::new(1.4, -1.7, 0.0), DVec3::new(1.4, -0.45, 1.75), 0.32, 0.07),
    (DVec3::new(-2.8, -1.7, 0.0), DVec3::new(-2.8, -0.45, 1.75), 0.20, 0.055),
];
const THICK: f64 = 0.08;
/// The speeds the carriage draws it on them at, m/s, and how fast it changes between them, m/s².
const SPEEDS: [f64; 4] = [5.0, 11.0, 17.0, 30.0];
const GATHERS: f64 = 2.0;

/// The boat in the tank.
pub struct Runabout {
    scene: Scene,
    hull: Option<HullBody>,
    slamming: Slamming,
    /// Its bottom's plating, and its bilge once that has cracked.
    plating: Option<Plating>,
    hold: Option<Hold>,
    /// The most its plates' welds have been stressed, Pa.
    stressed: f64,
    clock: u64,
    /// Whether the tank makes head waves.
    pub waves: bool,
    slam: f64,
    /// Its foils, if it has them, and what each did last.
    foils: Vec<(Hydrofoil, Flown)>,
    /// The speed the carriage is at, m/s, the one it goes to, and how hard it pulls, N.
    speed: [f64; 2],
    pull: f64,
    /// The water its bottom threw up of late, each throw in the place of the one [`FOLLOWED`] before it.
    thrown: [Option<Thrown>; FOLLOWED],
}

/// Water thrown up at one moment: the step's number, where the keel met the water then, m, and the sheet.
type Thrown = (u64, DVec3, Sheet);

/// How many times a second its spray is drawn as leaving it, and for how many of those it is followed.
const THROWS: u32 = 25;
const FOLLOWED: usize = 14;

/// How it does on its foils.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flying {
    /// How far its keel is over the still water, m.
    pub keel: f64,
    /// How hard the carriage pulls, N.
    pub pull: f64,
    /// What the foils carry of its weight.
    pub carried: f64,
    /// Their area in the water, m², the share of it that cavitates, and that air has got down to.
    pub foils: [f64; 3],
}

/// What the tank shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Running {
    /// Its speed, m/s.
    pub speed: f64,
    /// Its trim, bow up, rad.
    pub trim: f64,
    /// Its mean wetted length over its beam.
    pub wetted: f64,
    /// The hardest slam in the last second or so, Pa.
    pub slam: f64,
    /// Savitsky's own equilibrium on calm water at this speed.
    pub steady: Option<Equilibrium>,
}

impl Default for Runabout {
    fn default() -> Self {
        Self::new()
    }
}

/// Its centre of mass over the keel, m.
pub(super) const HEIGHT: f64 = 0.6;

impl Runabout {
    /// The boat at speed on calm water.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        // Placed as Savitsky's equilibrium has it: the transom as deep as the keel's wetted length at the trim makes it.
        let (trim, wetted) = steady(RUN.0).map_or((0.07, 2.0), |e| (e.trim.value(), e.wetted));
        let line = wetted * SIZE.z + 0.5 * dry(trim);
        let turn = DQuat::from_rotation_z(trim);
        let stern = turn * DVec3::new(-HULL.2, -HEIGHT, 0.0);
        let place = Pose::new(DVec3::Y * (-line * det::sin(trim) - stern.y), turn);
        let hull = afloat(scene.world_mut(), place, RUN.0);
        let speed = [RUN.0; 2];
        let plating = hull
            .as_ref()
            .map(|h| Plating::new(PlatingSpec::aluminium(Meters::new(PLATED.0), Meters::new(PLATED.1)), &h.shell));
        Self {
            scene,
            hull,
            slamming: Slamming::default(),
            plating,
            hold: None,
            stressed: 0.0,
            clock: 0,
            waves: false,
            slam: 0.0,
            foils: Vec::new(),
            speed,
            pull: 0.0,
            thrown: [None; FOLLOWED],
        }
    }

    /// The same boat on its foils, drawn slowly at first.
    #[must_use]
    pub fn on_foils() -> Self {
        let mut out = Self::new();
        out.speed = [SPEEDS[0]; 2];
        out.foils = FOILS
            .map(|(root, tip, chord, incidence)| {
                let foil = Foil { chord: Meters::new(chord), thick: THICK, idle: Radians::new(-0.035) };
                (Hydrofoil::vee(root, tip, foil, Radians::new(incidence), 10), Flown::default())
            })
            .into();
        out
    }

    /// Starts the tank's head waves; then runs on in them, all at once, until the first plate of its bottom cracks and every slam squirts the sea through it; then a new boat on calm water. On
    /// foils, has the carriage go to its next speed.
    pub fn act(&mut self) {
        if self.foils.is_empty() {
            self.runs_on();
        } else {
            let next = SPEEDS.into_iter().find(|s| *s > self.speed[1] + 0.1);
            self.speed[1] = next.unwrap_or(SPEEDS[0]);
        }
    }

    fn runs_on(&mut self) {
        let lasts = self.plating.as_ref().and_then(Plating::lasts);
        match (lasts, &self.hold, &mut self.plating, &self.hull) {
            (_, Some(_), ..) => *self = Self::new(),
            (Some(long), None, Some(plating), Some(hull)) if self.waves => {
                plating.go_on(long * 1.001);
                let room = Compartment::new(hull.shell.clone(), CubicMeters::new(0.0));
                self.hold = Some(Hold::new(Flooding::new(vec![room], plating.slits(&hull.shell))));
            }
            _ => self.waves = !self.waves,
        }
    }

    /// Its plating: the most its welds were stressed, Pa, how long it lasts in such a sea, h, its most tired weld's Miner sum, how many have cracked, and
    /// the water in it, kg. Nothing until it has slammed.
    #[must_use]
    pub fn plated(&self) -> Option<(f64, f64, f64, usize, f64)> {
        let plating = self.plating.as_ref()?;
        let (tired, cracked) = plating.tired();
        let water = self.hold.as_ref().map_or(0.0, |h| h.flooding.water().value() * SEA);
        Some((self.stressed, plating.lasts()?.value() / 3_600.0, tired, cracked, water))
    }

    /// The water's height at `x`, m, now.
    #[must_use]
    pub fn surface(&self, x: f64) -> f64 {
        level(self.waves, self.clock, x)
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            self.load();
            let _ = self.scene.step();
            self.clock += 1;
            self.throw();
        }
    }

    /// Keeps what its bottom throws up now, if a streak of spray is due to leave it.
    fn throw(&mut self) {
        let due = |clock: u64| clock * u64::from(THROWS) / u64::from(STEPS);
        let now = due(self.clock);
        if now == due(self.clock.saturating_sub(1)) {
            return;
        }
        let met = self.hull.as_ref().and_then(|h| self.world().pose(h.body)).map(|pose| {
            let (keel, along) = (pose.transform_point(DVec3::NEG_Y * HEIGHT), pose.rotation * DVec3::X);
            // Where it meets the water: aft from there the wetted edge runs out to the chine.
            keel - along * (keel.y / det::max(along.y, 1e-3))
        });
        let thrown = met.zip(self.sheet()).map(|(bow, sheet)| (self.clock, bow, sheet));
        let place = usize::try_from(now).unwrap_or(0) % FOLLOWED;
        if let Some(slot) = self.thrown.get_mut(place) {
            *slot = thrown;
        }
    }

    /// The water's and the carriage's forces for the coming step.
    fn load(&mut self) {
        let (waves, clock) = (self.waves, self.clock);
        let world = self.scene.world_mut();
        let Some(hull) = &mut self.hull else { return };
        let surface = |p: DVec3| Meters::new(level(waves, clock, p.x));
        let k = phase(clock, 0.0).1;
        let felt = if waves { Swell::under(hull, world, k, |p| swell(clock, p.x)) } else { Swell::CALM };
        let _ = hull.load_in(world, KilogramsPerCubicMeter::new(SEA), &surface, felt);
        let (Some(pose), Some((v, w))) = (world.pose(hull.body), world.velocity(hull.body)) else { return };
        let dt = world.settings().step.value();
        let [now, goal] = self.speed;
        self.speed[0] = now + det::clamp(goal - now, -GATHERS * dt, GATHERS * dt);
        self.pull = (self.speed[0] - v.x) * RUN.1 * HULL.1;
        world.apply_force(hull.body, DVec3::X * self.pull, pose.position);
        let still = |_: DVec3| DVec3::ZERO;
        for (foil, flown) in &mut self.foils {
            *flown = foil.load(world, hull.body, &water(), &surface, &still);
        }
        let placed = (pose.position, pose.rotation);
        let density = KilogramsPerCubicMeter::new(SEA);
        let past = v - felt.orbit;
        let hits = self.slamming.step(&hull.shell, placed, (past, w), (density, &surface), MetersPerSecond::new(0.5));
        if let Some(plating) = &mut self.plating {
            self.stressed = det::max(self.stressed, plating.slam(&hits, world.settings().step).value());
        }
        if let Some(hold) = &mut self.hold {
            // The sea by the boat's middle: its waves are longer than it is by far.
            if let Some(plating) = &self.plating {
                let _ = hold.flooding.pour(0, plating.squirts(&hits, density, world.settings().step));
            }
            let _ = hold.load(world, hull.body, (density, surface(pose.position)), world.settings().step);
        }
        let hardest = hits.iter().map(|h| h.pressure.value()).fold(0.0, f64::max);
        // The gauge falls away over about a second.
        self.slam = det::max(self.slam * det::exp(-1.0 / f64::from(STEPS)), hardest);
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Where the boat is, for the camera to follow.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        Some(self.world().pose(self.hull.as_ref()?.body)?.position)
    }

    /// What the tank shows.
    #[must_use]
    pub fn running(&self) -> Option<Running> {
        let hull = self.hull.as_ref()?;
        let body = hull.body;
        let (pose, (v, _)) = (self.world().pose(body)?, self.world().velocity(body)?);
        let ahead = pose.rotation * DVec3::X;
        let steady = steady(v.x);
        let trim = det::atan2(ahead.y, ahead.x);
        Some(Running { speed: v.x, trim, wetted: hull.on_plane().1, slam: self.slam, steady })
    }

    /// How it does on its foils; nothing with none.
    #[must_use]
    pub fn flying(&self) -> Option<Flying> {
        let _ = self.foils.first()?;
        let pose = self.world().pose(self.hull.as_ref()?.body)?;
        let sum = |of: fn(&Flown) -> f64| self.foils.iter().map(|(_, f)| of(f)).sum::<f64>();
        let wetted = det::max(sum(|f| f.wetted), 1e-9);
        Some(Flying {
            keel: pose.transform_point(DVec3::NEG_Y * HEIGHT).y,
            pull: self.pull,
            carried: sum(|f| f.lift.value()) / (HULL.1 * GRAVITY),
            foils: [wetted, sum(|f| f.cavitates * f.wetted) / wetted, sum(|f| f.aired * f.wetted) / wetted],
        })
    }

    /// The water its bottom throws up on each side, if it is in the water.
    #[must_use]
    pub fn sheet(&self) -> Option<Sheet> {
        let r = self.running().filter(|r| r.wetted > 0.0 && r.trim > 0.0)?;
        let hull = Planing { beam: Meters::new(SIZE.z), deadrise: Radians::new(HULL.0) };
        Some(kn_hydro::planing::sheet(&hull, Radians::new(r.trim), MetersPerSecond::new(r.speed)))
    }

    /// That water in the air, as streaks along the way it flies (size, m, and place), to draw: each left the bottom's wetted edge where that was then, and falls, whatever the boat has done since.
    /// Each keeps its place in the list; one not there has no size.
    #[must_use]
    pub fn spray(&self) -> Vec<(DVec3, Pose)> {
        let every = 1.0 / f64::from(THROWS);
        let mut list = Vec::new();
        // Eight streaks along each edge, thicker further out as the jet is.
        let edges = || [-1.0, 1.0].into_iter().flat_map(|s| (1..=8_u32).map(move |n| (s, f64::from(n) / 8.0)));
        for thrown in &self.thrown {
            let Some((left, bow, sheet)) = thrown else {
                list.extend(edges().map(|_| (DVec3::ZERO, Pose::IDENTITY)));
                continue;
            };
            let [ahead, out, up] = sheet.leaves.map(MetersPerSecond::value);
            let long = det::min(sheet.long.value(), SIZE.x);
            let age = f64::from(u32::try_from(self.clock.saturating_sub(*left)).unwrap_or(u32::MAX)) / f64::from(STEPS);
            for (side, n) in edges() {
                let from = *bow + DVec3::new(-n * long, 0.0, side * 0.5 * n * SIZE.z);
                let velocity = DVec3::new(ahead, up - GRAVITY * age, side * out);
                let at = from + DVec3::new(ahead, up - 0.5 * GRAVITY * age, side * out) * age;
                let thick = 0.03 + 0.05 * n;
                // There until its higher end is under too, so that none goes out while half of it is still in the air.
                let over = 0.5 * velocity.y.abs() * every + thick;
                let falls = at.y + over < self.surface(at.x);
                let size = DVec3::new(velocity.length() * every, thick, thick);
                let turn = DQuat::from_rotation_arc(DVec3::X, velocity.normalize_or(DVec3::X));
                list.push((if falls { DVec3::ZERO } else { size }, Pose::new(at, turn)));
            }
        }
        list
    }

    /// Its foils' arms and the struts they hang on, as boxes (size, m, and place), to draw.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let Some(pose) = self.hull.as_ref().and_then(|h| self.world().pose(h.body)) else { return Vec::new() };
        let mut out = Vec::new();
        for arm in self.foils.iter().flat_map(|(f, _)| &f.arms) {
            let ([root, tip], chord) = (arm.ends, arm.foil.chord.value());
            let along = (tip - root).normalize_or(DVec3::Z);
            let turn = DQuat::from_rotation_arc(DVec3::Z, along) * DQuat::from_rotation_z(arm.incidence.value());
            let size = DVec3::new(chord, arm.foil.thick * chord, (tip - root).length());
            out.push((size, pose.compose(&Pose::new(0.5 * (root + tip), turn))));
        }
        for (root, ..) in FOILS.into_iter().filter(|_| !self.foils.is_empty()) {
            let long = -HEIGHT - root.y;
            let at = Pose::at(root + DVec3::Y * (0.5 * long));
            out.push((DVec3::new(0.18, long, 0.03), pose.compose(&at)));
        }
        out
    }

    /// The hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        let Some(hull) = &self.hull else { return Vec::new() };
        let Some(pose) = self.world().pose(hull.body) else { return Vec::new() };
        hull.shell.triangles().map(|t| t.map(|v| pose.transform_point(v))).collect()
    }
}

/// The boat's hull at `place`, running at `speed` m/s; none if the world does not take it.
pub(super) fn afloat(world: &mut World, place: Pose, speed: f64) -> Option<HullBody> {
    let mass = HULL.1;
    let across = mass * (SIZE.y * SIZE.y + SIZE.z * SIZE.z) / 12.0;
    let along = mass * (GYRATION * SIZE.x) * (GYRATION * SIZE.x);
    let properties = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [across, along, along].map(KilogramMetersSquared::new),
        volume: CubicMeters::new(SIZE.x * SIZE.y * SIZE.z),
    };
    let fits = DVec3::new(2.0 * HULL.2, 0.6, SIZE.z);
    let mut desc = BodyDesc::dynamic(Shape::cuboid(fits), Material::ALUMINIUM, place).with_mass(properties);
    desc.velocity = DVec3::X * speed;
    let body = world.add_body(&desc).ok()?;
    let shell = vee(SIZE, HULL.0, 16, DVec3::new(HULL.2, HEIGHT, 0.0));
    let hull = HullBody::estimated(body, shell, CubicMeters::new(mass / SEA), water_of());
    Some(hull.planing(water().viscosity))
}

/// Savitsky's equilibrium for the boat at `speed` m/s on calm water.
fn steady(speed: f64) -> Option<Equilibrium> {
    let (deadrise, mass, centre) = HULL;
    let hull = Planing { beam: Meters::new(SIZE.z), deadrise: Radians::new(deadrise) };
    kn_hydro::planing::equilibrium(
        &hull,
        Kilograms::new(mass),
        Meters::new(centre),
        MetersPerSecond::new(speed),
        &water(),
    )
}

/// The water's density and gravity, for its pressure.
fn water_of() -> (KilogramsPerCubicMeter, MetersPerSecondSquared) {
    (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY))
}

/// How much further aft than the keel the chines enter the water at `trim`, m: `b tan β / (π tan τ)` (Savitsky 1964).
fn dry(trim: f64) -> f64 {
    SIZE.z * det::tan(HULL.0) / (core::f64::consts::PI * det::tan(trim))
}

/// The tank's surface at `x` after `clock` steps: still, or head waves of [`WAVES`] running at deep water's speed.
fn level(waves: bool, clock: u64, x: f64) -> f64 {
    if waves { 0.5 * WAVES.0 * det::sin(phase(clock, x).0) } else { 0.0 }
}

/// The waves' phase at `x` after `clock` steps, their wavenumber and their frequency.
fn phase(clock: u64, x: f64) -> (f64, f64, f64) {
    let k = core::f64::consts::TAU / WAVES.1;
    let omega = det::sqrt(GRAVITY * k);
    let time = f64::from(u32::try_from(clock).unwrap_or(u32::MAX)) / f64::from(STEPS);
    (k * x + omega * time, k, omega)
}

/// How fast the water gathers speed upward in them there, and its velocity.
fn swell(clock: u64, x: f64) -> (f64, DVec3) {
    let (phase, _, omega) = phase(clock, x);
    let (rise, fall) = (0.5 * WAVES.0 * det::sin(phase), 0.5 * WAVES.0 * det::cos(phase));
    let orbit = DVec3::new(-omega * rise, omega * fall, 0.0);
    (-omega * omega * rise, orbit)
}

#[cfg(test)]
mod tests {
    use super::Runabout;

    /// On its foils it leaves the water: at 5 m/s its hull still carries half of it, at 17 m/s the foils have all of it with its keel over half a
    /// metre up, on less than half their area, and it takes less than half the pull that the hull alone would plane with (Savitsky). At 30 m/s
    /// they cavitate.
    #[test]
    fn it_flies_on_its_foils() {
        let mut boat = Runabout::on_foils();
        let mut goes = |acts: u32| {
            (0..acts).for_each(|_| boat.act());
            (0..60 * 11).for_each(|_| boat.frame());
            (boat.running().unwrap(), boat.flying().unwrap())
        };
        let (_, slow) = goes(0);
        println!("{slow:?}");
        assert!(slow.keel < -0.3 && slow.carried < 0.7, "{slow:?}");
        let (run, fast) = goes(2);
        println!("{run:?} {fast:?}");
        assert!(fast.keel > 0.5 && fast.carried > 0.99 && fast.foils[0] < 0.5 * slow.foils[0], "{fast:?}");
        let alone = run.steady.unwrap().resistance.value();
        assert!(fast.pull < 0.5 * alone && fast.foils[1] == 0.0, "{} N against {alone}", fast.pull);
        let (_, most) = goes(1);
        println!("{most:?}");
        assert!(most.foils[1] > 0.9, "{most:?}");
    }

    /// The spray it threw stays in the air when it has left the water, and goes under where it comes down: none of it goes out in the air.
    #[test]
    fn its_spray_comes_down_whatever_it_does() {
        let mut boat = Runabout::on_foils();
        let (mut last, mut most) = (boat.spray(), 0);
        for k in 0..60 * 14 {
            if k == 60 * 4 {
                boat.act();
            }
            boat.frame();
            let now = boat.spray();
            for ((was, at), (is, _)) in last.iter().zip(&now) {
                assert!(was.x == 0.0 || is.x > 0.0 || at.position.y < 0.2, "beat {k}: {was} at {}", at.position);
            }
            most = most.max(now.iter().filter(|(size, _)| size.x > 0.0).count());
            last = now;
        }
        println!("{most} streaks at the most");
        assert!(most > 40);
    }

    /// Free to rise and trim on calm water, the boat settles at Savitsky's equilibrium; head waves make it slam.
    #[test]
    fn it_planes_at_savitskys_trim_and_slams_in_waves() {
        let mut boat = Runabout::new();
        for _ in 0..60 * 8 {
            boat.frame();
        }
        let calm = boat.running().unwrap();
        let steady = calm.steady.unwrap();
        println!("{calm:?}");
        assert!((calm.trim - steady.trim.value()).abs() < 1e-3, "{calm:?}");
        assert!((calm.wetted / steady.wetted - 1.0).abs() < 0.02 && calm.slam < 1.0, "{calm:?}");
        boat.act();
        let mut hardest = 0.0_f64;
        for _ in 0..60 * 15 {
            boat.frame();
            let r = boat.running().unwrap();
            hardest = hardest.max(r.slam);
            assert!(r.trim.abs() < 0.26, "{r:?}");
        }
        println!("hardest {hardest}");
        assert!(hardest > 50_000.0 && hardest < 500_000.0, "{hardest} Pa");
        // Every wave stresses its bottom's welds; run on so, a plate cracks where its bow slams, clear of the water but for that, and each slam squirts through its slit.
        let (stress, hours, ..) = boat.plated().unwrap();
        println!("{:.1} MPa, {hours:.0} h", stress / 1e6);
        assert!((10.0e6..200.0e6).contains(&stress) && (1.0..3_000.0).contains(&hours), "{stress} {hours}");
        boat.act();
        for _ in 0..60 * 30 {
            boat.frame();
        }
        println!("{:?}", boat.running());
        let (.., cracked, water) = boat.plated().unwrap();
        println!("{cracked} cracked, {water:.1} kg in it");
        assert!(cracked >= 1 && water > 0.1, "{cracked} {water}");
    }
}
