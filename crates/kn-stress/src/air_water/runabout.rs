//! The planing boat (`air-water.md` §8.2, bench 3): an 8 m, 3 t deep-V held at speed by the tank's carriage, free to
//! rise and trim, on the planing lift its own hull has at the moment ([`HullBody::planing`]: Savitsky's lift, Martin's
//! unsteady strips, the added inertia it carries), over calm water or head waves; every bottom panel that strikes the
//! water is read for Wagner's slam pressure ([`kn_hydro::Slamming`]). On calm water the boat settles where Savitsky's
//! equilibrium ([`kn_hydro::planing::equilibrium`]) puts it, which the test holds.

use kn_couple_air_water::{HullBody, Swell};
use kn_hydro::{Equilibrium, HydroMesh, Planing, Slamming};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    MetersPerSecondSquared, Radians,
};

use super::boat::{GRAVITY, SEA, water};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};

/// Its length, depth and chine beam, m.
const SIZE: DVec3 = DVec3::new(8.0, 1.2, 2.2);
/// Its deadrise, rad (20°), mass, kg, and centre of mass forward of the transom, m.
const HULL: (f64, f64, f64) = (0.349_065_85, 3_000.0, 3.0);
/// Its radius of gyration in pitch over its length.
const GYRATION: f64 = 0.25;
/// The carriage's speed, m/s, and how hard it holds it, 1/s.
const RUN: (f64, f64) = (15.0, 5.0);
/// The head waves' height, m, and length, m.
const WAVES: (f64, f64) = (0.4, 30.0);

/// The boat in the tank.
pub struct Runabout {
    scene: Scene,
    hull: Option<HullBody>,
    slamming: Slamming,
    clock: u64,
    /// Whether the tank makes head waves.
    pub waves: bool,
    slam: f64,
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

/// The hull's shell in its body's axes: a prism of the hull's deadrise with vertical sides, its forward third
/// narrowing to the stem, cut into stations so that each strip of bottom slams by itself.
fn shell() -> HydroMesh {
    const STATIONS: u32 = 16;
    let (deadrise, _, centre) = HULL;
    let rise = 0.5 * SIZE.z * det::tan(deadrise);
    let mut vertices = Vec::new();
    for i in 0..=STATIONS {
        let along = f64::from(i) / f64::from(STATIONS);
        let fine = det::clamp((along - 0.65) / 0.35, 0.0, 1.0);
        let half = 0.5 * SIZE.z * (1.0 - 0.95 * fine * fine);
        // The forefoot lifts as the bow narrows.
        let keel = -HEIGHT + 0.5 * SIZE.y * fine * fine;
        let chine = (keel + rise).min(SIZE.y - HEIGHT - 0.1);
        let x = SIZE.x * along - centre;
        let deck = SIZE.y - HEIGHT;
        vertices.extend([
            DVec3::new(x, keel, 0.0),
            DVec3::new(x, chine, half),
            DVec3::new(x, deck, half),
            DVec3::new(x, deck, -half),
            DVec3::new(x, chine, -half),
        ]);
    }
    let stations = usize::try_from(STATIONS).unwrap_or(0);
    let mut triangles = Vec::new();
    for i in 0..stations {
        let (a, b) = (5 * i, 5 * (i + 1));
        for k in 0..5 {
            let n = (k + 1) % 5;
            triangles.extend([[a + k, b + k, b + n], [a + k, b + n, a + n]]);
        }
    }
    for k in 1..4 {
        let last = 5 * stations;
        triangles.extend([[0, k, k + 1], [last, last + k + 1, last + k]]);
    }
    HydroMesh::new(vertices, triangles).unwrap_or_else(|_| HydroMesh::cuboid(SIZE))
}

/// Its centre of mass over the keel, m.
const HEIGHT: f64 = 0.6;

impl Runabout {
    /// The boat at speed on calm water.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let mass = HULL.1;
        let across = mass * (SIZE.y * SIZE.y + SIZE.z * SIZE.z) / 12.0;
        let along = mass * (GYRATION * SIZE.x) * (GYRATION * SIZE.x);
        let properties = MassProperties {
            mass: Kilograms::new(mass),
            inertia: [across, along, along].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(SIZE.x * SIZE.y * SIZE.z),
        };
        // Placed as Savitsky's equilibrium has it: the transom as deep as the keel's wetted length at the trim makes it.
        let (trim, wetted) = steady(RUN.0).map_or((0.07, 2.0), |e| (e.trim.value(), e.wetted));
        let line = wetted * SIZE.z + 0.5 * dry(trim);
        let turn = DQuat::from_rotation_z(trim);
        let stern = turn * DVec3::new(-HULL.2, -HEIGHT, 0.0);
        let place = Pose::new(DVec3::Y * (-line * det::sin(trim) - stern.y), turn);
        let fits = DVec3::new(2.0 * HULL.2, 0.6, SIZE.z);
        let mut desc = BodyDesc::dynamic(Shape::cuboid(fits), Material::ALUMINIUM, place).with_mass(properties);
        desc.velocity = DVec3::X * RUN.0;
        let body = scene.world_mut().add_body(&desc).ok();
        let afloat = CubicMeters::new(mass / SEA);
        let hull = body.map(|b| HullBody::estimated(b, shell(), afloat, water_of()).planing(water().viscosity));
        Self { scene, hull, slamming: Slamming::default(), clock: 0, waves: false, slam: 0.0 }
    }

    /// Starts or stops the tank's head waves.
    pub const fn act(&mut self) {
        self.waves = !self.waves;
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
        }
    }

    /// The water's and the carriage's forces for the coming step.
    fn load(&mut self) {
        let (waves, clock) = (self.waves, self.clock);
        let world = self.scene.world_mut();
        let Some(hull) = &mut self.hull else { return };
        let surface = |p: DVec3| Meters::new(level(waves, clock, p.x));
        let at = world.pose(hull.body).map_or(0.0, |p| p.position.x);
        let _ = hull.load_in(world, KilogramsPerCubicMeter::new(SEA), &surface, swell(waves, clock, at));
        let (Some(pose), Some((v, w))) = (world.pose(hull.body), world.velocity(hull.body)) else { return };
        world.apply_force(hull.body, DVec3::X * ((RUN.0 - v.x) * RUN.1 * HULL.1), pose.position);
        let placed = (pose.position, pose.rotation);
        let density = KilogramsPerCubicMeter::new(SEA);
        let past = v - swell(waves, clock, pose.position.x).orbit;
        let hits = self.slamming.step(&hull.shell, placed, (past, w), (density, &surface), MetersPerSecond::new(0.5));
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

    /// The hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        let Some(hull) = &self.hull else { return Vec::new() };
        let Some(pose) = self.world().pose(hull.body) else { return Vec::new() };
        hull.shell.triangles().map(|t| t.map(|v| pose.transform_point(v))).collect()
    }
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

/// How the water moves in them there.
fn swell(waves: bool, clock: u64, x: f64) -> Swell {
    if !waves {
        return Swell::CALM;
    }
    let (phase, wavenumber, omega) = phase(clock, x);
    let (rise, fall) = (0.5 * WAVES.0 * det::sin(phase), 0.5 * WAVES.0 * det::cos(phase));
    let orbit = DVec3::new(-omega * rise, omega * fall, 0.0);
    Swell { lift: -omega * omega * rise, wavenumber, orbit, ..Swell::CALM }
}

#[cfg(test)]
mod tests {
    use super::Runabout;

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
    }
}
