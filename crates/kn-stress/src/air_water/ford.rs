//! The river-fording bench (`air-water.md` §8.2, bench 5): two of AW4's 4×4s side by side at a ford 1.2 m deep, one
//! breathing through its stock intake behind the grille and one through a snorkel. The road dips into
//! the river and out of it up 10 % banks. As they wade their sealed
//! underbodies take weight off the wheels; the stock engine draws the river and its crank locks; the other drives out.

use kn_couple_air_water::Medium;
use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_units::{KilogramsPerCubicMeter, MetersPerSecond, PascalSeconds};

use super::boat::GRAVITY;
use super::fleet::PER_FRAME;
use super::truck::{CRUISE, Truck, Underfoot};

/// The ford along the road: where its near bank starts and its far bank ends, m, the banks' length, m, its depth at
/// the middle, m, and its flow across the road, m/s. Its surface is level with the road.
pub const FORD: ([f64; 2], f64, f64, f64) = ([12.0, 48.0], 12.0, 1.2, 1.0);
/// The trucks' lanes apart, m.
const APART: f64 = 5.0;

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
    Underfoot { level: 0.0, flow: DVec3::Z * (flow * -bed / depth), bed, normal }
}

/// The two trucks at the ford.
pub struct Ford {
    world: World,
    /// The stock truck, then the one with the snorkel.
    trucks: Vec<Truck>,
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
        let trucks = trucks.collect();
        let medium = Medium {
            wind: DVec3::ZERO,
            density: KilogramsPerCubicMeter::new(1.225),
            viscosity: PascalSeconds::new(1.789_4e-5),
            sound: MetersPerSecond::new(340.3),
        };
        Self { world, trucks, medium }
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
                truck.air(&mut self.world, &self.medium, dt);
                truck.wade(&mut self.world, &riverbed);
                truck.drive(&mut self.world, &riverbed);
            }
            self.world.step();
        }
    }

    /// The trucks' readouts, the stock one first.
    #[must_use]
    pub fn instruments(&self) -> Vec<Wading> {
        let read = |truck: &Truck| {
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
            })
        };
        self.trucks.iter().filter_map(read).collect()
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
        let mut lifted = 0.0_f64;
        for _ in 0..40 * 60 {
            ford.frame();
            let now = ford.instruments();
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
    }
}
