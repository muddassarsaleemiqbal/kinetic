//! The planing boat (`air-water.md` §8.2, bench 3): an 8 m, 3 t deep-V held at speed by the tank's carriage, free to
//! rise and trim, on Savitsky's planing lift at the trim and wetted length it has at the moment ([`kn_hydro::planing`]),
//! over calm water or head waves; every bottom panel that strikes the water is read for Wagner's slam pressure
//! ([`kn_hydro::Slamming`]).
//!
//! Savitsky's lift is for steady running, and following it from moment to moment porpoises: the lift that comes and
//! goes with the boat's own heaving and pitching acts where the water is being set moving. That part is slender-body
//! theory's, as M. Martin has it (*Theoretical Determination of Porpoising Instability of High-Speed Planing Boats*,
//! DTNSRDC 76-0068, 1976): each strip of bottom sinking at `w` hands the water passing it momentum `m w`, so its lift is
//! `−V ∂(m w)/∂x`, with `m` the water a strip carries, growing from the keel's entry to the chines' and full from there
//! aft. The full `m` is Savitsky's own lift slope over `V²`, slender-body theory's answer for a steady trim. The water's
//! added inertia itself is left out, so heave and pitch settle faster than a real boat's. On calm water the boat
//! settles where Savitsky's equilibrium ([`kn_hydro::planing::equilibrium`]) puts it, which the test holds. Slam
//! pressures are read, not pushed back: the lift already carries the boat.

use kn_hydro::planing::{lift_coefficient, pressure_centre};
use kn_hydro::{Equilibrium, HydroMesh, Planing, Slamming};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Shape, World};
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
/// The least trim Savitsky's equations are read at, rad (0.5°), as in the equilibrium's search.
const LEAST: f64 = 0.008_726_646;

/// The boat in the tank.
pub struct Runabout {
    scene: Scene,
    body: Option<BodyId>,
    shell: HydroMesh,
    slamming: Slamming,
    clock: u64,
    /// Whether the tank makes head waves.
    pub waves: bool,
    wetted: f64,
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
        Self {
            scene,
            body,
            shell: shell(),
            slamming: Slamming::default(),
            clock: 0,
            waves: false,
            wetted: 0.0,
            slam: 0.0,
        }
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
        let Some(body) = self.body else { return };
        let (Some(pose), Some((v, w))) = (world.pose(body), world.velocity(body)) else { return };
        let (deadrise, mass, centre) = HULL;
        let ahead = pose.rotation * DVec3::X;
        let keel = |x: f64| pose.position + pose.rotation * DVec3::new(x - centre, -HEIGHT, 0.0);
        let surface = |p: DVec3| Meters::new(level(waves, clock, p.x));
        // The water's slope under the bottom and the trim against it.
        let (stern, fore) = (keel(0.0), keel(0.5 * SIZE.x));
        let rise = |p: DVec3| surface(p).value();
        let slope = (rise(fore) - rise(stern)) / (fore.x - stern.x);
        let speed = det::max(v.x, 1.0);
        let hull_trim = det::max(det::atan2(ahead.y, ahead.x) - slope, LEAST);
        // The keel's wetted length from the transom's depth, less half of the chines' dry part.
        let depth = det::max(rise(stern) - stern.y, 0.0);
        let line = det::clamp(depth / det::sin(hull_trim), 0.0, SIZE.x);
        let dry = dry(hull_trim);
        let mean = if line > dry { line - 0.5 * dry } else { 0.5 * line * line / det::max(dry, 1e-9) };
        self.wetted = mean / SIZE.z;
        let still = kn_hydro::wet(&self.shell, (pose.position, pose.rotation), water_of(), &surface, pose.position);
        if self.wetted <= 1e-3 {
            // The transom clear of the water: whatever of the bow is in it floats.
            world.apply_force(body, still.force, still.centre);
        } else {
            let coefficient = speed / det::sqrt(GRAVITY * SIZE.z);
            let pressure = 0.5 * SEA * speed * speed * SIZE.z * SIZE.z;
            let lift = |trim: f64| {
                let c = lift_coefficient(Radians::new(trim), self.wetted, coefficient, Radians::new(deadrise));
                det::max(c, 0.0) * pressure
            };
            let at = keel(pressure_centre(self.wetted, coefficient) * mean);
            let steady = lift(hull_trim);
            // Square to the bottom, as his equilibrium has it; the carriage takes the part that is drag. A bow buried
            // in a wave rides on its buoyancy where that is more.
            if steady >= still.force.y {
                let up = pose.rotation * DVec3::Y;
                world.apply_force(body, up * (steady / det::max(up.y, 0.5)), at);
            } else {
                world.apply_force(body, still.force, still.centre);
            }
            // The water a strip carries, `m`, aft of the chines' entry, and its sum and first moment over the wetted
            // length, growing as the square of the beam wetted from the keel's entry to the chines'.
            let full = (lift(hull_trim * 1.01) - steady) / (hull_trim * 0.01 * speed * speed);
            let (level_part, growing) = if line > dry { (line - dry, dry) } else { (0.0, line) };
            let stern_mass = full * det::clamp(growing / dry, 0.0, 1.0) * det::clamp(growing / dry, 0.0, 1.0);
            let carried = stern_mass * (level_part + growing / 3.0);
            let moment = stern_mass
                * (0.5 * level_part * level_part + level_part * growing / 3.0 + growing * growing / 12.0)
                - carried * centre;
            let unsteady = -speed * stern_mass * (v.y - w.z * centre);
            let couple = -centre * unsteady - speed * (carried * v.y + moment * w.z);
            // The water falls away from a bottom that rises faster than it can follow: it never pulls the boat down.
            let held = if unsteady < -steady { steady / -unsteady } else { 1.0 };
            let (unsteady, couple) = (unsteady * held, couple * held);
            world.apply_force(body, DVec3::Y * unsteady, pose.position);
            let arm = DVec3::X * 0.5;
            world.apply_force(body, DVec3::Y * couple, pose.position + arm);
            world.apply_force(body, DVec3::Y * -couple, pose.position - arm);
        }
        world.apply_force(body, DVec3::X * ((RUN.0 - v.x) * RUN.1 * mass), pose.position);
        let placed = (pose.position, pose.rotation);
        let density = KilogramsPerCubicMeter::new(SEA);
        let hits = self.slamming.step(&self.shell, placed, (v, w), (density, &surface), MetersPerSecond::new(0.5));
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
        Some(self.world().pose(self.body?)?.position)
    }

    /// What the tank shows.
    #[must_use]
    pub fn running(&self) -> Option<Running> {
        let body = self.body?;
        let (pose, (v, _)) = (self.world().pose(body)?, self.world().velocity(body)?);
        let ahead = pose.rotation * DVec3::X;
        let steady = steady(v.x);
        let trim = det::atan2(ahead.y, ahead.x);
        Some(Running { speed: v.x, trim, wetted: self.wetted, slam: self.slam, steady })
    }

    /// The hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        let Some(pose) = self.body.and_then(|b| self.world().pose(b)) else { return Vec::new() };
        self.shell.triangles().map(|t| t.map(|v| pose.transform_point(v))).collect()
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
    if !waves {
        return 0.0;
    }
    let (height, length) = WAVES;
    let k = core::f64::consts::TAU / length;
    let time = f64::from(u32::try_from(clock).unwrap_or(u32::MAX)) / f64::from(STEPS);
    0.5 * height * det::sin(k * x + det::sqrt(GRAVITY * k) * time)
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
        assert!((calm.trim - steady.trim.value()).abs() < 1e-4, "{calm:?}");
        assert!((calm.wetted / steady.wetted - 1.0).abs() < 1e-3 && calm.slam < 1.0, "{calm:?}");
        boat.act();
        let mut hardest = 0.0_f64;
        for _ in 0..60 * 15 {
            boat.frame();
            let r = boat.running().unwrap();
            hardest = hardest.max(r.slam);
            assert!(r.trim.abs() < 0.26, "{r:?}");
        }
        assert!(hardest > 50_000.0 && hardest < 500_000.0, "{hardest} Pa");
    }
}
