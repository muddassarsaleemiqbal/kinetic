use kn_impact::{Catch, Latch, Opening};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Newtons, NewtonsPerMeter, Radians};

use super::Closure;

/// The door: its width along the car, its height and its mass.
const DOOR: (f64, f64, f64) = (1.0, 1.1, 25.0);

/// A 1.5 t car floating free, its left door hinged at its front edge and shut, opening outwards along +z.
struct Car {
    world: World,
    body: BodyId,
    door: BodyId,
    closure: Closure,
}

impl Car {
    fn new() -> Self {
        let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let mut add = |size: DVec3, mass: f64, at: DVec3| {
            let material =
                Material { density: KilogramsPerCubicMeter::new(mass / size.element_product()), ..Material::STEEL };
            let id = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(at))).unwrap();
            world.set_group(id, 1);
            id
        };
        let (w, h, mass) = DOOR;
        let body = add(DVec3::new(4.0, 1.2, 1.6), 1_500.0, DVec3::ZERO);
        let door = add(DVec3::new(w, h, 0.05), mass, DVec3::new(0.0, 0.0, 0.85));
        let limits = Some([Radians::new(0.0), Radians::new(1.2)]);
        // Hinged ahead of it, at x = 0.5: turning about +y swings its rear edge, at −x, out along +z.
        let (on_car, on_door) = (DVec3::new(0.5 * w, 0.0, 0.85), DVec3::new(0.5 * w, 0.0, 0.0));
        let desc = JointDesc::new(JointKind::Hinge { limits }, on_car, on_door, DVec3::Y);
        let hinge = world.add_joint(body, door, &desc).unwrap();
        let opening = Opening {
            door: [Meters::new(w), Meters::new(h)],
            gap: Meters::new(0.002),
            edge: Meters::new(0.05),
            stiffness: NewtonsPerMeter::new(1e6),
            crumple: Newtons::new(10e3),
            friction: 0.4,
        };
        Self { closure: Closure::new((body, DVec3::X), hinge, Latch::CAR, opening), world, body, door }
    }

    /// Shoved at `g` times gravity in towards its far side for `steps` steps, the whole car as one: the striker's
    /// load at the end, its door lagging outward.
    fn shoved(&mut self, g: f64, steps: u32) -> f64 {
        let push = -DVec3::Z * (g * 9.806_65 * 1_525.0);
        for _ in 0..steps {
            self.closure.prepare(&mut self.world).unwrap();
            let at = self.world.pose(self.body).unwrap().position;
            self.world.apply_force(self.body, push, at);
            self.world.step();
        }
        self.closure.load[1].value()
    }

    /// Its door pulled outward at its latch's edge with `force` for a second, or until it is half open: how far it opens.
    fn pulled(&mut self, force: f64) -> f64 {
        for _ in 0..240 {
            self.closure.prepare(&mut self.world).unwrap();
            if self.closure.swung(&self.world).value() < 0.5 {
                let pose = self.world.pose(self.door).unwrap();
                let edge = pose.position + pose.rotation * DVec3::new(-0.5 * DOOR.0, 0.0, 0.0);
                self.world.apply_force(self.door, pose.rotation * DVec3::Z * force, edge);
            }
            self.world.step();
        }
        self.closure.swung(&self.world).value()
    }
}

/// A door's latch takes half of what its mass lags by, its hinge the rest: a car shoved sideways at 60 g loads the striker
/// with 25 · 60 · 9.81 / 2 = 7.4 kN, inside the 9 kN it is proved to; at 80 g, 9.8 kN, it bursts, the safety catch after it,
/// and the door swings open.
#[test]
fn a_side_impact_bursts_a_door_latch_past_its_rating() {
    let mut held = Car::new();
    let load = held.shoved(60.0, 24);
    assert!((load / 7_355.0 - 1.0).abs() < 0.03, "{load} N");
    assert_eq!(held.closure.latch.catch, Catch::Full);
    let mut burst = Car::new();
    let _ = burst.shoved(80.0, 24);
    assert_eq!(burst.closure.latch.catch, Catch::Open);
    assert!(burst.closure.swung(&burst.world).value() > 0.3, "{}", burst.closure.swung(&burst.world));
}

/// On its handle a whole door opens to 150 N, and shut again it catches. With its frame racked by 15 mm the same hand, and a
/// man's 700 N, leave it shut; 1.76 kN of drag gives to a pry bar's 2.5 kN, and past its edge it swings free.
#[test]
fn a_racked_frame_jams_its_door_until_it_is_pried() {
    let mut car = Car::new();
    assert!(car.pulled(700.0) < 1e-3, "the latch");
    car.closure.handle = true;
    assert!(car.pulled(150.0) > 0.5);
    let mut racked = Car::new();
    racked.closure.rack(Meters::new(0.015));
    racked.closure.handle = true;
    assert!(racked.closure.jammed());
    assert!(racked.pulled(150.0) < 1e-3 && racked.pulled(700.0) < 1e-3);
    assert!(racked.pulled(2_500.0) > 0.5);
}
