//! A barge rammed in the side (`air-water-hydro.md` §6.1): the plating the ram tears is the hole the sea comes in by
//! ([`kn_couple_impact::Breaches`]), so how it is struck decides whether it floats.

use kn_couple_impact::{Before, Breaches, Fascia, Way};
use kn_flood::{Flooding, Opening, Room};
use kn_impact::{Character, Panel};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::{Joules, KilogramsPerCubicMeter, Meters, Pascals, SquareMeters};

use super::super::crew::Scene;
use super::super::fleet::{PER_FRAME, STEPS};
use super::{Afloat, BARGE, Barge, LADEN};

/// The plated strake along its side: how long and how high it is and how deep it stands as a body, m, its middle over
/// the keel, m, and its mass, kg.
const STRAKE: DVec3 = DVec3::new(6.0, 1.2, 0.05);
const MIDDLE: f64 = 0.7;
const PLATED: f64 = 280.0;
/// The ram: a bow's bulb, its radius and half its length, m, its ship's mass, kg, and how high it strikes, m over the keel.
const BULB: f64 = 0.35;
const LONG: f64 = 1.65;
const BOW: f64 = 12_000.0;
const STRIKES: f64 = 0.4;
/// How long after the blow the ram has backed off, s.
const BACKS: u32 = 1;

/// The side's plating: 5 mm of mild steel on frames 0.8 m apart.
const fn plating() -> Panel {
    Panel {
        thickness: Meters::new(0.005),
        yield_strength: Pascals::new(235e6),
        ultimate: Pascals::new(360e6),
        ductility: 0.25,
        crease: 0.0,
        reach: Meters::new(0.4),
        character: Character::Ductile,
    }
}

/// A barge of so many rooms and the ship that runs into it.
pub struct Rammed {
    scene: Scene,
    barge: Barge,
    side: [Fascia; 1],
    breaches: Breaches,
    ram: Option<BodyId>,
    before: Before,
    steps: u32,
}

impl Rammed {
    /// A barge of `rooms` afloat, a bow about to strike it amidships at `speed` m/s. `None` if a part cannot be made.
    #[must_use]
    pub fn new(rooms: u32, speed: f64) -> Option<Self> {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let mut barge = Barge::launch(world, DVec3::ZERO, rooms, false, super::Kept::Open)?;
        let hull = world.pose(barge.body())?;
        let keel = |up: f64, out: f64| hull.transform_point(DVec3::new(0.0, up - LADEN.1, 0.5 * BARGE.z + out));
        let strake = weigh(Shape::cuboid(STRAKE), PLATED, Pose::at(keel(MIDDLE, 0.5 * STRAKE.z)), DVec3::ZERO);
        let strake = world.add_body(&strake).ok()?;
        let at = DVec3::new(0.0, MIDDLE - LADEN.1, 0.5 * BARGE.z);
        let weld = JointDesc::new(JointKind::Fixed, at, DVec3::Z * (-0.5 * STRAKE.z), DVec3::Z);
        world.add_joint(barge.body(), strake, &weld).ok()?;
        let side = Fascia::on(world, (strake, DVec3::Z), (plating(), Joules::new(500.0)), (30, 6), Meters::new(1.0))?;
        // The middle room, the one it strikes.
        let room = usize::try_from(rooms / 2).ok()?;
        let whole = Opening::round(DVec3::ZERO, Meters::new(0.0), [Room::Sea, Room::Compartment(room)]);
        barge.hold.flooding = Flooding::new(barge.hold.flooding.compartments().to_vec(), vec![whole]);
        let breaches = Breaches { hull: barge.body(), ways: vec![(0, Way::Sheet(0))] };
        let turned = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        let start = Pose::new(keel(STRIKES, STRAKE.z + BULB + LONG + 0.02), turned);
        let bulb = Shape::Capsule { half_length: Meters::new(LONG), radius: Meters::new(BULB) };
        let ram = weigh(bulb, BOW, start, DVec3::Z * -speed);
        let ram = world.add_body(&ram).ok()?;
        world.set_group(ram, 7);
        Some(Self { scene, barge, side: [side], breaches, ram: Some(ram), before: Before::default(), steps: 0 })
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            let world = self.scene.world_mut();
            if self.steps == BACKS * STEPS
                && let Some(ram) = self.ram.take()
            {
                world.remove_body(ram);
            }
            self.breaches.read(world, &self.side, &[], &mut self.barge.hold.flooding);
            self.barge.load(world, 1.0 / f64::from(STEPS));
            self.before.read(world);
            let _ = self.scene.step();
            let [side] = &mut self.side;
            side.struck(self.scene.world_mut(), &self.before);
            self.steps += 1;
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// How it floats, and the hole torn in its side.
    #[must_use]
    pub fn afloat(&self) -> Option<(Afloat, SquareMeters)> {
        let [side] = &self.side;
        Some((self.barge.afloat(self.world())?, side.cage.hole()))
    }
}

/// A body of `shape` weighing `mass`, kg.
fn weigh(shape: Shape, mass: f64, at: Pose, velocity: DVec3) -> BodyDesc {
    let density = KilogramsPerCubicMeter::new(mass / shape.volume().value());
    let mut desc = BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, at);
    desc.velocity = velocity;
    desc
}

#[cfg(test)]
mod tests {
    use super::Rammed;

    /// Nudged at walking pace the side dents and stays whole, and the barge floats dry. Rammed at 8 m/s it tears, and the sea
    /// comes in by the tear: undivided, the barge goes over; with bulkheads the same tear floods one room and it floats.
    #[test]
    fn a_barge_goes_down_by_the_hole_its_ram_tore() {
        for (rooms, speed, minutes) in [(1, 0.8, 1), (1, 8.0, 3), (5, 8.0, 3)] {
            let mut r = Rammed::new(rooms, speed).unwrap();
            let mut frames = 0;
            while frames < 3_600 * minutes && !r.afloat().unwrap().0.over() {
                r.frame();
                frames += 1;
            }
            let (now, hole) = r.afloat().unwrap();
            println!("{rooms} rooms at {speed} m/s: {hole:.3} torn; after {} s {now:.2?}", frames / 60);
            if speed < 1.0 {
                assert!(hole.value() == 0.0 && now.water == 0.0 && r.side[0].work > 0.0, "{now:?}");
            } else {
                assert!(hole.value() > 0.05 && now.water > 1.0, "{hole} let in {} m³", now.water);
                assert_eq!(now.over(), rooms == 1, "{rooms} rooms: {now:?}");
            }
        }
    }
}
