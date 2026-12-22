//! The river-fording bench (`air-water.md` §8.2, bench 5): two of AW4's 4×4s side by side at a ford 1.2 m deep, one
//! breathing through its stock intake behind the grille and one through a snorkel. The road dips into
//! the river and out of it up 10 % banks. As they wade their sealed
//! underbodies take weight off the wheels; the stock engine draws the river and its crank locks; the other drives out. Each has its battery in an open tray under the
//! bonnet, and the river takes current from its posts while they are under.

use kn_couple_air_water::{Medium, Wiring};
use kn_math::DVec3;
use kn_net::dc::{Battery, Resistor};
use kn_net::protection::{Enclosure, Live, Proof, RIVER, Wet};
use kn_net::{Domain, Network, Node};
use kn_physics::{Settings, World};
use kn_units::{
    Coulombs, KilogramsPerCubicMeter, Meters, MetersPerSecond, Ohms, PascalSeconds, Radians, Seconds, SquareMeters,
};

use super::boat::GRAVITY;
use super::fleet::PER_FRAME;
use super::truck::{CRUISE, Truck, Underfoot};
use crate::seen::Roll;

/// The ford along the road: where its near bank starts and its far bank ends, m, the banks' length, m, its depth at
/// the middle, m, and its flow across the road, m/s. Its surface is level with the road.
pub const FORD: ([f64; 2], f64, f64, f64) = ([12.0, 48.0], 12.0, 1.2, 1.0);
/// The trucks' lanes apart, m.
const APART: f64 = 5.0;
/// A battery tray's foot under the bonnet, chassis axes: 0.7 m off the road.
const TRAY: DVec3 = DVec3::new(2.0, -0.45, -0.6);

/// A truck's 12 V, 60 Ah battery in its open tray, its posts' 20 cm² 0.2 m over the foot.
struct Electrics {
    net: Network<f64>,
    tray: Wiring,
}

impl Electrics {
    fn new(truck: &Truck) -> Self {
        let mut net = Network::<f64>::default();
        let post = net.node(Domain::Electric);
        let charge = Coulombs::new(60.0 * 3600.0);
        net.add(Battery::lead_acid(post, Node::REFERENCE, 6, Ohms::new(0.01), charge));
        let leak = net.add(Resistor::new(post, Node::REFERENCE, Ohms::new(1e12)));
        let live = Live { height: Meters::new(0.2), area: SquareMeters::new(2e-3), paths: 0.0 };
        let size = (SquareMeters::new(0.04), Meters::new(0.25));
        let enclosure = Enclosure::new(Proof::None, size, SquareMeters::new(1e-3), Radians::new(0.0), live);
        Self { net, tray: Wiring { body: truck.chassis, at: TRAY, enclosure, leak } }
    }

    /// `dt` passes over it in the river.
    fn step(&mut self, world: &World, dt: f64) {
        let dt = Seconds::new(dt);
        let water = |p: DVec3| (Meters::new(riverbed(p).level), RIVER);
        let _ = self.tray.wade(world, water, &Wet::default(), dt, &mut self.net);
        let _ = self.net.step(dt);
    }

    /// The current the water takes from it, A.
    fn leak(&self) -> f64 {
        self.net.get(self.tray.leak).map_or(0.0, |r| r.current().value())
    }
}

/// The road at a point, dipping into the river and out of it.
#[must_use]
pub fn riverbed(p: DVec3) -> Underfoot {
    let ([near, far], bank, depth, flow) = FORD;
    if p.x <= near || p.x >= far {
        return Underfoot::ROAD;
    }
    let grade = depth / bank;
    let (bed, slope) = if p.x < near + bank {
        (-(p.x - near) * grade, -grade)
    } else if p.x > far - bank {
        (-(far - p.x) * grade, grade)
    } else {
        (-depth, 0.0)
    };
    let normal = DVec3::new(-slope, 1.0, 0.0).normalize();
    // The river runs over the deep of the ford and slackens up its banks.
    Underfoot { level: 0.0, flow: DVec3::Z * (flow * -bed / depth), bed, normal, grip: None }
}

/// The two trucks at the ford.
pub struct Ford {
    world: World,
    /// The stock truck, then the one with the snorkel.
    trucks: Vec<Truck>,
    /// Their electrics, in the same order.
    electrics: Vec<Electrics>,
    medium: Medium,
}

/// One truck's readouts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wading {
    /// Whether it breathes through a snorkel.
    pub snorkel: bool,
    /// How far along the road it is, m.
    pub at: f64,
    /// Its speed ahead, m/s.
    pub speed: f64,
    /// The water's depth where it is, m.
    pub depth: f64,
    /// The share of its weight the water carries.
    pub floating: f64,
    /// Whether its engine turns.
    pub running: bool,
    /// The water its locked cylinder drew, cm³.
    pub drawn: f64,
    /// The current the river takes from its battery's posts, A.
    pub leak: f64,
    /// Its cooling fan's speed, rad/s, and whether it has its blades.
    pub fan: (f64, bool),
}

impl Default for Ford {
    fn default() -> Self {
        Self::new()
    }
}

impl Ford {
    /// The trucks a few lengths short of the river, rolling at wading speed.
    #[must_use]
    pub fn new() -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let trucks = [(false, 1), (true, 2)].into_iter().filter_map(|(snorkel, group)| {
            let lane = if snorkel { APART / 2.0 } else { -APART / 2.0 };
            Truck::add(&mut world, DVec3::Z * lane, CRUISE.1, snorkel, group)
        });
        let trucks: Vec<Truck> = trucks.collect();
        let electrics = trucks.iter().map(Electrics::new).collect();
        let medium = Medium {
            wind: DVec3::ZERO,
            density: KilogramsPerCubicMeter::new(1.225),
            viscosity: PascalSeconds::new(1.789_4e-5),
            sound: MetersPerSecond::new(340.3),
        };
        Self { world, trucks, electrics, medium }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 60 fps frame: four steps.
    pub fn frame(&mut self) {
        let dt = self.world.settings().step.value();
        for _ in 0..PER_FRAME {
            for truck in &mut self.trucks {
                truck.air(&mut self.world, &self.medium, &riverbed, dt);
                truck.wade(&mut self.world, &riverbed);
                truck.drive(&mut self.world, &riverbed);
            }
            self.world.step();
        }
        for electrics in &mut self.electrics {
            electrics.step(&self.world, dt * f64::from(PER_FRAME));
        }
    }

    /// The trucks' wheels as they stand and turn.
    #[must_use]
    pub fn wheels(&self) -> Vec<Roll> {
        self.trucks.iter().flat_map(|t| t.seen(&self.world)).collect()
    }

    /// The trucks' readouts, the stock one first.
    #[must_use]
    pub fn instruments(&self) -> Vec<Wading> {
        let read = |(truck, electrics): (&Truck, &Electrics)| {
            let pose = self.world.pose(truck.chassis)?;
            let (v, _) = self.world.velocity(truck.chassis)?;
            Some(Wading {
                snorkel: truck.snorkel,
                at: pose.position.x,
                speed: v.dot(pose.rotation * DVec3::X),
                depth: riverbed(pose.position).depth(),
                floating: truck.floating(),
                running: truck.running(),
                drawn: truck.drowned() * 1e6,
                leak: electrics.leak(),
                fan: (truck.cooling.fan_speed, truck.cooling.sound.0),
            })
        };
        self.trucks.iter().zip(&self.electrics).filter_map(read).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::{FORD, Ford};

    /// The stock truck stops in the river with its crank locked on water, where the water carries part of its weight,
    /// and the one with the snorkel drives out the far side with its engine running (HYDW-10's two trucks on wheels).
    #[test]
    fn the_stock_truck_drowns_and_the_snorkel_crosses() {
        let mut ford = Ford::new();
        let (mut lifted, mut slowest) = (0.0_f64, f64::INFINITY);
        for _ in 0..40 * 60 {
            ford.frame();
            let now = ford.instruments();
            slowest = slowest.min(now[1].fan.0);
            lifted = lifted.max(now[1].floating);
            if now[1].at > FORD.0[1] + 5.0 {
                break;
            }
        }
        let now = ford.instruments();
        let (stock, snorkel) = (now[0], now[1]);
        assert!(!stock.running && stock.drawn > 0.0, "{stock:?}");
        assert!(stock.at > FORD.0[0] && stock.at < FORD.0[1], "{stock:?}");
        assert!(snorkel.running && snorkel.at > FORD.0[1], "{snorkel:?}");
        assert!((0.3..0.7).contains(&lifted), "the water carried {lifted}");
        // The river stalls its fan on the clutch and bends no blade into the core; out of it, it turns again.
        assert!(slowest < 10.0 && snorkel.fan.0 > 2.0 * slowest && snorkel.fan.1, "{slowest} rad/s, {snorkel:?}");
        // The stock truck stands with its posts under: 12.7 V over the 126 Ω of a river round 20 cm² of metal.
        assert!((stock.leak - 0.1008).abs() < 0.001 && snorkel.leak < 1e-6, "{stock:?} {snorkel:?}");
    }
}
