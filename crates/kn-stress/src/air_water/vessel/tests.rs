//! The ship's helm, cranes, pumps and power on a still sea.

use kn_couple_air_water::Swell;
use kn_math::{DVec3, det};
use kn_physics::{Settings, World};
use kn_units::Meters;

use super::super::boat::SEA;
use super::{Plant, Ship};

/// A ship on a still sea in no wind.
struct Calm {
    world: World,
    ship: Ship,
    plant: Plant,
}

impl Calm {
    fn new() -> Self {
        let mut world = World::new(Settings { step: kn_units::Seconds::new(1.0 / 240.0), ..Settings::default() });
        let ship = Ship::launch(&mut world, DVec3::ZERO, 0.0).unwrap();
        let plant = ship.plant().unwrap();
        Self { world, ship, plant }
    }

    /// Its course, rad, and how fast it goes along it, m/s.
    fn course(&self) -> (f64, f64) {
        let ahead = self.world.pose(self.ship.body()).unwrap().rotation * DVec3::X;
        let (v, _) = self.world.velocity(self.ship.body()).unwrap();
        (det::atan2(ahead.z, ahead.x), v.dot(ahead))
    }

    fn run(&mut self, steps: u32) {
        let dt = self.world.settings().step;
        for _ in 0..steps {
            let still = |_: DVec3| Meters::new(0.0);
            self.ship.work(&mut self.world, &mut self.plant, Meters::new(0.0));
            self.ship.load(&mut self.world, &still, (Swell::CALM, DVec3::ZERO), dt);
            self.world.step();
        }
    }
}

/// Off its course, it puts its helm over and its head comes round. Its rudders' side force is what their area in the screws' wash
/// makes by hand: `C_L = 2π sin δ / (1 + 2/Λ)`, Prandtl's wing of aspect ratio 1.37, at the wash's `√(v² + 2 T / (ρ A))`.
#[test]
fn it_answers_its_helm() {
    let mut calm = Calm::new();
    calm.ship.heading = -0.4;
    calm.run(5 * 240);
    let (angle, force) = (calm.ship.rudders.angle(), calm.ship.rudders.force().z);
    let disc = core::f64::consts::FRAC_PI_4 * 4.2 * 4.2;
    let along = calm.course().1;
    let wash = det::sqrt(along * along + 2.0 * (calm.ship.thrust / 4.0) / (SEA * disc));
    let lift = core::f64::consts::TAU * det::sin(angle) / (1.0 + 2.0 / (2.6 / 1.9));
    let hand = 2.0 * 2.6 * 1.9 * 0.5 * SEA * wash * wash * lift;
    println!("rudder {angle} rad, {force} N, by hand {hand} N in {wash} m/s");
    assert!(angle > 0.1 && (force / hand - 1.0).abs() < 0.15, "{force} N, by hand {hand} N");
    calm.run(15 * 240);
    assert!(calm.course().0 < -0.08, "{} rad", calm.course().0);
}

/// With the bow holed, both pumps come on, each about its design's 100 m³ an hour: far less than comes in. With one set out of fuel
/// the bus is saved by letting its load go: the pumps come back on the other set, and the cranes stay on their brakes.
#[test]
fn its_pumps_and_cranes_run_on_its_sets() {
    let mut calm = Calm::new();
    calm.run(12 * 240);
    let hangs = |c: &Calm| {
        let each = c.ship.cranes.iter().map(|k| k.working(&c.world).unwrap());
        each.map(|w| w.tension).sum::<f64>() / 4.0
    };
    let mut pull = 0.0;
    for _ in 0..240 {
        calm.run(1);
        pull += hangs(&calm) / 240.0;
    }
    let weight = 20_000.0 * 9.806_65;
    println!("ropes {pull} N, sets {} W", calm.plant.power());
    assert!(calm.ship.cranes.len() == 4 && (pull / weight - 1.0).abs() < 0.05, "{pull} N");
    assert!(calm.plant.powered() && calm.plant.power() > 150e3, "{} W", calm.plant.power());

    calm.ship.hole();
    calm.run(12 * 240);
    let (pumped, bus) = (calm.plant.pumped() * 3600.0, calm.plant.bus());
    println!("pumped {pumped} m³/h, {} m³ in it, {bus:?}", calm.ship.flooded());
    assert!((pumped / 200.0 - 1.0).abs() < 0.1 && (bus.hertz / 50.0 - 1.0).abs() < 0.02, "{pumped} m³/h");

    calm.plant.sets_mut()[1].fuel(false);
    calm.run(40 * 240);
    let (pumped, bus) = (calm.plant.pumped() * 3600.0, calm.plant.bus());
    println!("one set: pumped {pumped} m³/h, {bus:?}, {} W", calm.plant.power());
    assert!(pumped > 150.0 && (bus.hertz / 50.0 - 1.0).abs() < 0.02 && !calm.plant.powered(), "{pumped} m³/h, {bus:?}");
}
