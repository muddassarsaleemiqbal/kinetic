//! A box barge, 10 × 4 × 2 m with cargo on its deck, for the lab's benches (`air-water.md` §8.2): the tilt test that
//! finds its metacentric height (bench 3), and a pair of them holed alike, one undivided and one with bulkheads and a
//! bilge pump (bench 4).
//!
//! The barge rides on its shell's pressure ([`kn_couple_air_water::HullBody`]) and its rooms' water weighs on it where
//! it lies ([`kn_flood::Flooding`]), so its stability and the free surface that takes it away both come from the
//! geometry, and so does what stills its roll: the water its own bottom and sides push aside
//! ([`HullBody::dragged`]).

use kn_couple_air_water::HullBody;
use kn_flood::{Compartment, Flooding, Opening, Room};
use kn_hydro::HydroMesh;
use kn_math::{DVec3, det};
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, Seconds,
};

use super::boat::{GRAVITY, SEA};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use super::shell::compartments_at;

mod rammed;

pub use rammed::Rammed;

/// Its length, depth and beam, m.
pub const BARGE: DVec3 = DVec3::new(10.0, 2.0, 4.0);
/// Its mass with its cargo, kg, and its centre of mass over the keel, m.
const LADEN: (f64, f64) = (40_000.0, 1.65);
/// The breach's diameter, m, and its centre over the keel, m, in the starboard side amidships of the end room.
const BREACH: (f64, f64) = (0.1, 0.25);
/// The bilge pump's flow, m³/s: 60 m³ an hour.
const PUMP: f64 = 60.0 / 3_600.0;
/// How much faster than real time the holed barges' water runs. A 10 cm hole takes half an hour to fill the undivided
/// one; the hull, which rolls in seconds, follows either way.
pub const HURRY: f64 = 20.0;

/// The barge's metacentric height floating upright and dry, m: `GM = KB + I/∇ − KG`, its centre of buoyancy's height,
/// its waterplane's second moment over its volume and its centre of mass's height.
#[must_use]
pub fn metacentric() -> f64 {
    let volume = LADEN.0 / SEA;
    let draft = volume / (BARGE.x * BARGE.z);
    draft / 2.0 + BARGE.x * BARGE.z * BARGE.z * BARGE.z / 12.0 / volume - LADEN.1
}

/// One barge.
#[derive(Clone, Debug)]
pub struct Barge {
    hull: HullBody,
    flooding: Flooding,
    pumped: Option<usize>,
}

impl Barge {
    /// A barge floating upright at `at` on the sea, its hold split into `rooms`, with a breach into the first of them
    /// when `breached` and a bilge pump there when `pumped`.
    fn launch(world: &mut World, at: DVec3, rooms: u32, breached: bool, pumped: bool) -> Option<Self> {
        let (mass, centre) = LADEN;
        let volume = CubicMeters::new(mass / SEA);
        let draft = volume.value() / (BARGE.x * BARGE.z);
        let (box_, offset) = (BARGE * BARGE, DVec3::Y * (0.5 * BARGE.y - centre));
        // The hull and cargo as one box's inertia; what matters to the bench is the centre's height.
        let inertia = [box_.y + box_.z, box_.x + box_.z, box_.x + box_.y].map(|s| mass * s / 12.0);
        let properties = MassProperties {
            mass: Kilograms::new(mass),
            inertia: inertia.map(KilogramMetersSquared::new),
            volume: CubicMeters::new(BARGE.x * BARGE.y * BARGE.z),
        };
        // The collider keeps to the shape's own centre at the centre of mass, so it is the box from the deck that
        // fits about it; nothing touches the barge here.
        let fits = DVec3::new(BARGE.x, 2.0 * (BARGE.y - centre), BARGE.z);
        let place = Pose::at(at + DVec3::Y * (centre - draft));
        let desc = BodyDesc::dynamic(Shape::cuboid(fits), Material::STEEL, place).with_mass(properties);
        let body = world.add_body(&desc).ok()?;
        let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
        let shell = HydroMesh::block(offset - BARGE / 2.0, offset + BARGE / 2.0);
        let hull = HullBody::estimated(body, shell, volume, water).dragged(super::boat::water().viscosity);
        let hold: Vec<Compartment> = compartments_at(BARGE, rooms, offset)
            .into_iter()
            .map(|s| Compartment::new(s, CubicMeters::new(0.0)))
            .collect();
        let middle = -0.5 * BARGE.x + 0.5 * BARGE.x / f64::from(rooms.max(1));
        let hole = DVec3::new(middle, BREACH.1 - centre, 0.5 * BARGE.z);
        let between = [Room::Sea, Room::Compartment(0)];
        let openings = if breached { vec![Opening::round(hole, Meters::new(BREACH.0), between)] } else { Vec::new() };
        Some(Self { hull, flooding: Flooding::new(hold, openings), pumped: pumped.then_some(0) })
    }

    /// Its body.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.hull.body
    }

    /// Puts the water's forces on it for the coming step on a still sea, and steps its flooding and pump over `dt`.
    fn load(&mut self, world: &mut World, dt: f64) {
        let level = |_: DVec3| Meters::new(0.0);
        let _ = self.hull.load(world, KilogramsPerCubicMeter::new(SEA), &level);
        let Some(pose) = world.pose(self.body()) else { return };
        let placed = (pose.position, pose.rotation);
        let gravity = MetersPerSecondSquared::new(GRAVITY);
        let _ = self.flooding.step(placed, Meters::new(0.0), Seconds::new(dt), gravity);
        if let Some(room) = self.pumped {
            self.flooding.pump(room, CubicMeters::new(PUMP * dt));
        }
        for room in self.flooding.compartments() {
            let water = room.water().value();
            if water > 0.0 {
                world.apply_force(self.hull.body, DVec3::Y * (-SEA * GRAVITY * water), room.sound(placed).centre);
            }
        }
    }

    /// What it shows.
    #[must_use]
    pub fn afloat(&self, world: &World) -> Option<Afloat> {
        let pose = world.pose(self.body())?;
        let up = pose.rotation * DVec3::Y;
        let across = pose.rotation * DVec3::Z;
        Some(Afloat {
            heel: det::atan2(-across.y, up.y),
            water: self.flooding.water().value(),
            displaced: self.hull.last().volume.value(),
        })
    }

    /// Its hull's box, m, and place, to draw: the collider is a smaller one, about its centre of mass.
    #[must_use]
    pub fn parts(&self, world: &World) -> Vec<(DVec3, Pose)> {
        let Some(pose) = world.pose(self.body()) else { return Vec::new() };
        let offset = DVec3::Y * (0.5 * BARGE.y - LADEN.1);
        vec![(BARGE, pose.compose(&Pose::at(offset)))]
    }
}

/// How a barge floats.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Afloat {
    /// Its heel to starboard (its +z side down), rad, from −π to π.
    pub heel: f64,
    /// The water in its rooms, m³.
    pub water: f64,
    /// What it displaces, m³.
    pub displaced: f64,
}

impl Afloat {
    /// Whether it has gone over: heeled past 60°.
    #[must_use]
    pub fn over(&self) -> bool {
        self.heel.abs() > core::f64::consts::FRAC_PI_3
    }
}

/// The tilt test (HYDW-08a's still-water half): a weight carried across the deck heels the barge until its righting
/// moment carries the weight's, `tan φ = w d / (Δ GM)` (IMO 2008 Intact Stability Code, Part B, annex 1).
pub struct Inclining {
    scene: Scene,
    barge: Option<Barge>,
    /// The weight moved, as its share of the way across: 0 on the centreline, ±1 at the far marks.
    pub shift: f64,
    aim: f64,
}

/// The weight moved, kg, and how far each way it goes, m: about 4° of heel, inside which the righting arm is still
/// straight.
const INCLINING: (f64, f64) = (400.0, 1.5);

impl Default for Inclining {
    fn default() -> Self {
        Self::new()
    }
}

impl Inclining {
    /// The barge afloat with its weight on the centreline.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let barge = Barge::launch(scene.world_mut(), DVec3::ZERO, 1, false, false);
        Self { scene, barge, shift: 0.0, aim: 0.0 }
    }

    /// Sends the weight to starboard, then to port, then back amidships.
    pub fn act(&mut self) {
        self.aim = if self.aim > 0.5 {
            -1.0
        } else if self.aim < -0.5 {
            0.0
        } else {
            1.0
        };
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let Some(barge) = &mut self.barge else { return };
        for _ in 0..PER_FRAME {
            let dt = 1.0 / f64::from(STEPS);
            // Winched across at half a metre a second.
            self.shift += det::clamp(self.aim - self.shift, -0.5 * dt / INCLINING.1, 0.5 * dt / INCLINING.1);
            let world = self.scene.world_mut();
            barge.load(world, dt);
            if let Some(pose) = world.pose(barge.body()) {
                // The barge's mass counts the weight on the centreline: moving it is a couple.
                let weight = DVec3::Y * (-INCLINING.0 * GRAVITY);
                let out = pose.rotation * (DVec3::Z * (self.shift * INCLINING.1));
                world.apply_force(barge.body(), weight, pose.position + out);
                world.apply_force(barge.body(), -weight, pose.position);
            }
            let _ = self.scene.step();
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// How far off the centreline the weight is, m, to starboard.
    #[must_use]
    pub const fn offset(&self) -> f64 {
        self.shift * INCLINING.1
    }

    /// The heel, rad, the metacentric height it shows, m (none with the weight amidships), and the box's own, m.
    #[must_use]
    pub fn found(&self) -> Option<(f64, Option<f64>, f64)> {
        let heel = self.barge.as_ref()?.afloat(self.world())?.heel;
        let moment = INCLINING.0 * self.shift * INCLINING.1;
        let found = (moment.abs() > 1.0 && heel.abs() > 1e-4).then(|| moment / (LADEN.0 * det::tan(heel)));
        Some((heel, found, metacentric()))
    }

    /// The hull and the weight on its deck, to draw.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let Some(barge) = &self.barge else { return Vec::new() };
        let mut out = barge.parts(self.world());
        if let Some(pose) = self.world().pose(barge.body()) {
            let at = DVec3::new(0.0, BARGE.y - LADEN.1 + 0.25, self.shift * INCLINING.1);
            out.push((DVec3::splat(0.5), pose.compose(&Pose::at(at))));
        }
        out
    }
}

/// The two barges holed alike, side by side: the first undivided, the second with four bulkheads and a pump in the
/// holed room.
pub struct Twins {
    scene: Scene,
    /// The undivided barge and the divided one.
    pub barges: [Option<Barge>; 2],
    clock: u64,
}

impl Default for Twins {
    fn default() -> Self {
        Self::new()
    }
}

impl Twins {
    /// Both afloat, just holed.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let undivided = Barge::launch(world, DVec3::Z * -5.0, 1, true, false);
        let divided = Barge::launch(world, DVec3::Z * 5.0, 5, true, true);
        Self { scene, barges: [undivided, divided], clock: 0 }
    }

    /// One 60 fps frame, the water running [`HURRY`] times as fast.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            for barge in self.barges.iter_mut().flatten() {
                barge.load(self.scene.world_mut(), HURRY / f64::from(STEPS));
            }
            let _ = self.scene.step();
            self.clock += 1;
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// How long the water has run, s.
    #[must_use]
    pub fn elapsed(&self) -> f64 {
        HURRY * f64::from(u32::try_from(self.clock).unwrap_or(u32::MAX)) / f64::from(STEPS)
    }

    /// How each floats.
    #[must_use]
    pub fn afloat(&self) -> [Option<Afloat>; 2] {
        self.barges.each_ref().map(|b| b.as_ref()?.afloat(self.world()))
    }

    /// Both hulls, to draw.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        self.barges.iter().flatten().flat_map(|b| b.parts(self.world())).collect()
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;

    use super::{Inclining, Twins, metacentric};

    /// The heel a weight moved across the deck gives finds the metacentric height the box's own shape has.
    #[test]
    fn the_tilt_test_finds_the_barges_metacentric_height() {
        let mut test = Inclining::new();
        test.act();
        for _ in 0..60 * 40 {
            test.frame();
        }
        // Still swinging a little about it, as a real one does: the swings' mean is read.
        let (mut heel, frames) = (0.0, 60 * 40);
        for _ in 0..frames {
            test.frame();
            heel += test.found().unwrap().0 / f64::from(frames);
        }
        let (_, _, own) = test.found().unwrap();
        let found = 400.0 * 1.5 / (40_000.0 * heel.tan());
        assert!((own - metacentric()).abs() < 1e-12 && (found / own - 1.0).abs() < 0.05, "{found} against {own}");
    }

    /// Pushed over 20° and left, its own bottom and sides still its roll: a drag of `q ω²`, so each half swing of
    /// amplitude `A` is damped at `4 q A / 3π I` of critical (Himeno 1981), `q = ½ ρ (C/2) (L B⁴/32 + L (d₁⁴ − d₀⁴)/2)` =
    /// 34,800 N·m·s² for a bottom 4 m wide and two sides from `d₀` = 0.67 m to `d₁` = 1.65 m under its centre: 3.6 % at
    /// 13°, 1.8 % at 7°, and up to a hundredth more for the sway that comes with it.
    #[test]
    fn its_own_bottom_and_sides_still_its_roll() {
        let mut test = Inclining::new();
        let barge = test.barge.as_ref().unwrap();
        let (body, inertia) = (barge.body(), 40_000.0 * 20.0 / 12.0 + barge.hull.added.inertia.x_axis.x);
        let world = test.scene.world_mut();
        let at = world.pose(body).unwrap().position;
        let push = DVec3::Y * (0.35 * 80_000.0 * 240.0);
        world.apply_force(body, push, at - DVec3::Z);
        world.apply_force(body, -push, at + DVec3::Z);
        let half = 0.5 * 1_025.0 * 0.5 * kn_hydro::drag::PLATE;
        let q = half * 10.0 * (256.0 / 32.0 + 0.5 * (1.65_f64.powi(4) - (1.65 - 40.0 / 41.0_f64).powi(4)));
        assert!((q / 34_800.0 - 1.0).abs() < 1e-3, "{q}");
        let (mut last, mut peak, mut rising) = (0.0_f64, 0.0_f64, true);
        for _ in 0..60 * 40 {
            test.frame();
            let heel = test.barge.as_ref().unwrap().afloat(test.world()).unwrap().heel;
            if (heel > last) != rising {
                let damped = (peak / last).abs().ln() / core::f64::consts::PI;
                let mean = 0.5 * (peak.abs() + last.abs());
                let by_hand = 4.0 * q * mean / (3.0 * core::f64::consts::PI * inertia);
                println!("{mean:.3} rad: {damped:.4} of critical, by hand {by_hand:.4}");
                // The first push is no swing, and past 14° its bottom is coming out of the water.
                assert!(peak == 0.0 || mean > 0.25 || (0.0..0.0105).contains(&(damped - by_hand)));
                (peak, rising) = (last, !rising);
            }
            last = heel;
        }
        assert!(peak.abs() < 0.13 && peak != 0.0, "{peak}");
    }

    /// Holed alike, the undivided barge's own water rolls it over; bulkheads and a pump keep the other up.
    #[test]
    fn the_undivided_barge_goes_over_and_the_divided_one_floats() {
        let mut twins = Twins::new();
        for _ in 0..60 * 40 {
            twins.frame();
        }
        let [undivided, divided] = twins.afloat().map(Option::unwrap);
        assert!(undivided.over(), "{undivided:?}");
        assert!(!divided.over() && divided.heel.abs() < 0.2 && divided.water < 10.0, "{divided:?}");
    }
}
