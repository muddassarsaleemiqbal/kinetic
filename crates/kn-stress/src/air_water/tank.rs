//! The towing tank and the wake basin (`air-water.md` §8.2, bench 3): a trawler's size of hull in
//! Wigley's form towed at a set speed, its resistance read off the tow line against its own viscous and wave-making parts, and a workboat driving past another
//! lying still, which its Kelvin wake then rocks (HYDW-09's arrangement, with [`super::boat`]'s boats).

use kn_couple_air_water::{HullBody, Swell};
use kn_hydro::{Hull, HydroMesh, Wake};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    MetersPerSecondSquared, Seconds,
};

use super::boat::{Boat, Class, GRAVITY, SEA, calm, water};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};

/// The tow's speeds, m/s, in turn: the hull's hull speed lies between the last two.
const SPEEDS: [f64; 4] = [2.0, 4.0, 5.5, 7.0];
/// The towed hull's waterline length, beam and draft, and its freeboard, m.
const HULL: (f64, f64, f64, f64) = (24.0, 6.0, 2.8, 1.6);
/// Its centre of mass over its keel, m.
const CENTRE: f64 = 2.2;
/// How hard the carriage corrects the towed hull's speed, 1/s.
const GRIP: f64 = 2.0;
/// The passing boat's speed, m/s, how far abeam it passes, m, and how far short of the other it starts, m. At 5 m/s its
/// length Froude number is 0.5; past that a boat planes, which this one's displacement hull does not know.
const PASS: (f64, f64, f64) = (5.0, 12.0, 40.0);

/// The hull on its tow line.
pub struct Tow {
    scene: Scene,
    hull: Option<HullBody>,
    particulars: Option<Hull>,
    mass: f64,
    pick: usize,
    line: f64,
}

/// Wigley's parabolic hull, the towing tanks' mathematical test form: under water its half-breadth is
/// `(B/2) (1 − (2x/L)²) (1 − (d/T)²)` at depth `d` (W. C. S. Wigley, "Calculated and measured wave resistance of a
/// series of forms defined algebraically", *Transactions of the Institution of Naval Architects* 86, 1942), over it
/// wall-sided to its deck, in the axes of a body whose centre is [`CENTRE`] over the keel.
fn wigley() -> HydroMesh {
    const ALONG: u32 = 20;
    /// The waterlines, as shares of the draft over the keel; the last is the deck.
    const LINES: [f64; 7] = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0];
    let (length, beam, draft, freeboard) = HULL;
    let mut vertices = Vec::new();
    for side in [1.0, -1.0] {
        for i in 0..=ALONG {
            let x = length * (f64::from(i) / f64::from(ALONG) - 0.5);
            let fine = 1.0 - (2.0 * x / length) * (2.0 * x / length);
            for (k, up) in LINES.into_iter().enumerate() {
                let half = 0.5 * beam * fine * (1.0 - (1.0 - up) * (1.0 - up));
                let y = draft * up + if k + 1 == LINES.len() { freeboard } else { 0.0 };
                vertices.push(DVec3::new(x, y - CENTRE, side * half));
            }
        }
    }
    let (rows, columns) = (LINES.len(), usize::try_from(ALONG).unwrap_or(0) + 1);
    let other = rows * columns;
    let mut triangles = Vec::new();
    for i in 0..columns - 1 {
        for k in 0..rows - 1 {
            let [a, b, c, d] = [i * rows + k, (i + 1) * rows + k, (i + 1) * rows + k + 1, i * rows + k + 1];
            triangles.extend([[a, b, c], [a, c, d]]);
            triangles.extend([[a, c, b], [a, d, c]].map(|t| t.map(|v| v + other)));
        }
        let (a, b) = (i * rows + rows - 1, (i + 1) * rows + rows - 1);
        triangles.extend([[a, b, b + other], [a, b + other, a + other]]);
    }
    HydroMesh::new(vertices, triangles).unwrap_or_else(|_| HydroMesh::cuboid(DVec3::new(length, draft, beam)))
}

/// What the tow reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resistance {
    /// Its speed, m/s.
    pub speed: f64,
    /// Its length Froude number.
    pub froude: f64,
    /// The speed at which `Fn` is 0.4, m/s: its hull speed.
    pub hull_speed: f64,
    /// The tow line's pull, N.
    pub pull: f64,
    /// The viscous and the wave-making resistance at that speed, N.
    pub parts: [f64; 2],
}

impl Default for Tow {
    fn default() -> Self {
        Self::new()
    }
}

impl Tow {
    /// The hull at rest, the carriage starting at its first speed.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let shell = wigley();
        let (length, beam, draft, freeboard) = HULL;
        let level = |_: DVec3| Meters::new(0.0);
        let afloat = DVec3::Y * (CENTRE - draft);
        let particulars = kn_hydro::resist::measure(&shell, (afloat, DQuat::IDENTITY), &level, DVec3::X);
        let volume = particulars.as_ref().map_or(1.0, |h| h.volume.value());
        let mass = SEA * volume;
        // A ship's radii of gyration: about 0.35 of the beam in roll, a quarter of the length in pitch and yaw.
        let [roll, pitch] = [0.35 * beam, 0.25 * length].map(|k| mass * k * k);
        let properties = MassProperties {
            mass: Kilograms::new(mass),
            inertia: [roll, pitch, pitch].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(volume),
        };
        let fits = Shape::cuboid(DVec3::new(0.8 * length, 2.0 * (draft + freeboard - CENTRE), 0.5 * beam));
        let desc = BodyDesc::dynamic(fits, Material::STEEL, Pose::at(afloat)).with_mass(properties);
        let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
        let body = scene.world_mut().add_body(&desc).ok();
        let hull = body.map(|b| {
            HullBody::estimated(b, shell, CubicMeters::new(volume), water).keeled(super::boat::water().viscosity)
        });
        Self { scene, hull, particulars, mass, pick: 0, line: 0.0 }
    }

    /// The carriage's next speed.
    pub const fn act(&mut self) {
        self.pick = (self.pick + 1) % SPEEDS.len();
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let (Some(hull), Some(particulars)) = (&mut self.hull, &self.particulars) else { return };
        let aim = SPEEDS.get(self.pick).copied().unwrap_or(0.0);
        for _ in 0..PER_FRAME {
            let world = self.scene.world_mut();
            let _ = hull.load(world, KilogramsPerCubicMeter::new(SEA), &|_| Meters::new(0.0));
            if let (Some(pose), Some((v, _))) = (world.pose(hull.body), world.velocity(hull.body)) {
                let ahead = pose.rotation * DVec3::X;
                let along = v.dot(ahead);
                let [viscous, wave] = calm(particulars, along.abs());
                let drag = (viscous + wave) * along.signum();
                // The carriage makes up what the hull has just met and corrects what is left of the speed, no harder
                // than 1 m/s².
                self.line = drag + det::clamp(GRIP * (aim - along), -1.0, 1.0) * self.mass;
                world.apply_force(hull.body, ahead * self.line, pose.position);
            }
            let _ = self.scene.step();
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Where the hull is, for the camera to follow.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        Some(self.world().pose(self.hull.as_ref()?.body)?.position)
    }

    /// What the line reads.
    #[must_use]
    pub fn resistance(&self) -> Option<Resistance> {
        let (body, hull) = (self.hull.as_ref()?.body, self.particulars.as_ref()?);
        let (pose, (v, _)) = (self.world().pose(body)?, self.world().velocity(body)?);
        let speed = v.dot(pose.rotation * DVec3::X);
        let gravity = MetersPerSecondSquared::new(GRAVITY);
        Some(Resistance {
            speed,
            froude: hull.froude(MetersPerSecond::new(speed), gravity),
            hull_speed: 0.4 * det::sqrt(GRAVITY * hull.length.value()),
            pull: self.line,
            parts: calm(hull, speed.abs()),
        })
    }

    /// The hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        let Some(pose) = self.hull.as_ref().and_then(|h| self.world().pose(h.body)) else { return Vec::new() };
        wigley().triangles().map(|t| t.map(|v| pose.transform_point(v))).collect()
    }
}

/// Two workboats: one under way past the other at rest.
pub struct Wakes {
    scene: Scene,
    boats: Option<[Boat; 2]>,
    wake: Wake,
    clock: u64,
    /// The most the still boat has heeled since the last pass began, rad.
    pub most_heel: f64,
}

/// What the basin shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rocked {
    /// The wake's rise at the still boat, m.
    pub rise: f64,
    /// Its pitch, bow up, and its heel, rad.
    pub attitude: [f64; 2],
    /// Its centre's height over its still-water height, m.
    pub heave: f64,
    /// How far past it the other boat is, m.
    pub past: f64,
}

impl Default for Wakes {
    fn default() -> Self {
        Self::new()
    }
}

impl Wakes {
    /// The pass begun: the runner [`PASS`]'s distance short of the boat lying at the origin across its course.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let (_, abeam, run) = PASS;
        let start = DVec3::new(-run, 0.0, abeam);
        let world = scene.world_mut();
        let still = Boat::launch(world, Class::Workboat, DVec3::ZERO, 0.0, false).ok();
        let runner = Boat::launch(world, Class::Workboat, start, 0.0, false).ok();
        let boats = still.zip(runner).map(|(mut still, mut runner)| {
            still.drives.clear();
            runner.drives.clear();
            [still, runner]
        });
        Self { scene, boats, wake: Wake::new(1), clock: 0, most_heel: 0.0 }
    }

    /// Runs the pass again.
    pub fn act(&mut self) {
        *self = Self::new();
    }

    /// The simulation's time.
    fn now(&self) -> Seconds {
        Seconds::new(f64::from(u32::try_from(self.clock).unwrap_or(u32::MAX)) / f64::from(STEPS))
    }

    /// The wake's rise at `(x, z)`, m, for the lab to draw the water.
    #[must_use]
    pub fn rise(&self, x: f64, z: f64) -> f64 {
        self.wake.at(DVec3::new(x, 0.0, z), self.now(), MetersPerSecondSquared::new(GRAVITY)).height.value()
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let gravity = MetersPerSecondSquared::new(GRAVITY);
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        for _ in 0..PER_FRAME {
            let now = self.now();
            let Some([still, runner]) = &mut self.boats else { return };
            let wake = &self.wake;
            let world = self.scene.world_mut();
            let surface = |p: DVec3| wake.at(p, now, gravity).height;
            let at = world.pose(still.body()).map_or(DVec3::ZERO, |p| p.position);
            // A wake's waves keep pace with the boat that made them: `k = g/U²`.
            let orbit = wake.at(at, now, gravity).velocity;
            let swell = Swell { orbit, wavenumber: GRAVITY / (PASS.0 * PASS.0), ..Swell::CALM };
            let _ = still.load(world, &surface, swell, dt);
            let _ = runner.load(world, &|_| Meters::new(0.0), Swell::CALM, dt);
            if let (Some(pose), Some((v, _))) = (world.pose(runner.body()), world.velocity(runner.body())) {
                // Driven at its speed, its waves from its own wave-making resistance (as in [`super::fleet`]).
                let [rubs, making] = runner.particulars().map_or([0.0; 2], |hull| calm(&hull, v.length()));
                let push = GRIP * (PASS.0 - v.x) * runner.class.mass() + rubs + making;
                world.apply_force(runner.body(), DVec3::X * push, pose.position);
                if let Some(hull) = &runner.particulars() {
                    let density = KilogramsPerCubicMeter::new(water().density.value());
                    let amplitude =
                        kn_hydro::wake::amplitude(kn_units::Newtons::new(making), hull.beam, density, gravity);
                    self.wake.emit(pose.position, v, amplitude, now);
                }
            }
            let _ = self.scene.step();
            self.clock += 1;
            if let Some(shown) = self.rocked() {
                let [_, heel] = shown.attitude;
                self.most_heel = det::max(self.most_heel, heel.abs());
            }
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// How the still boat rides.
    #[must_use]
    pub fn rocked(&self) -> Option<Rocked> {
        let [still, runner] = self.boats.as_ref()?;
        let (pose, other) = (self.world().pose(still.body())?, self.world().pose(runner.body())?);
        let (ahead, across) = (pose.rotation * DVec3::X, pose.rotation * DVec3::Z);
        let size = still.class.size();
        let floating = 0.5 * size.y - still.class.mass() / (SEA * size.x * size.z);
        Some(Rocked {
            rise: self.rise(pose.position.x, pose.position.z),
            attitude: [det::asin(det::clamp(ahead.y, -1.0, 1.0)), det::asin(det::clamp(-across.y, -1.0, 1.0))],
            heave: pose.position.y - floating,
            past: other.position.x - pose.position.x,
        })
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;

    use super::{SPEEDS, Tow, Wakes};

    /// Held at a speed, the tow line pulls the hull's own resistance, and past hull speed it is mostly waves.
    #[test]
    fn the_tow_line_reads_the_hulls_resistance() {
        let mut tow = Tow::new();
        let mut last = 0.0;
        for speed in SPEEDS {
            for _ in 0..60 * 12 {
                tow.frame();
            }
            let read = tow.resistance().unwrap();
            let [viscous, wave] = read.parts;
            assert!((read.speed / speed - 1.0).abs() < 0.01, "{read:?}");
            assert!((read.pull / (viscous + wave) - 1.0).abs() < 0.02 && read.pull > last, "{read:?}");
            last = read.pull;
            tow.act();
        }
    }

    /// The still boat lies quiet until the runner is past, then its wake rocks it.
    #[test]
    fn the_passing_boats_wake_rocks_the_still_one() {
        let mut basin = Wakes::new();
        let mut before = 0.0_f64;
        let mut after = 0.0_f64;
        for _ in 0..60 * 16 {
            basin.frame();
            let shown = basin.rocked().unwrap();
            let moved = shown.attitude[1].abs();
            let runner = basin.world().pose(basin.boats.as_ref().unwrap()[1].body()).unwrap();
            assert!((runner.rotation * DVec3::X).y.abs() < 0.2, "{runner:?}");
            if shown.past < 0.0 { before = before.max(moved) } else { after = after.max(moved) }
        }
        assert!(before < 0.1 * after && after > 0.01, "{before} before, {after} after");
    }
}
