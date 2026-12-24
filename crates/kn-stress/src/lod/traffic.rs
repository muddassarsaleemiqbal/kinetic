//! The car far away and come near (`docs/design/lod-systems.md` §3, LOD-16; plan 1.40): what it is to the statistical
//! world, worked out from the car itself, and the car set down whole where its statistical twin is.

use kn_aero_surface::{Panel, Shape};
use kn_couple_lod::{EngineSweep, aero_polar, arrive, engine_map, engine_smoke};
use kn_couple_traction::{Road, RoadPoint};
use kn_lod_systems::{AeroPolar, Against, Archetype, Built, Drive, Driver, Ring, Treads};
use kn_math::DVec3;
use kn_physics::Pose;
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    Amps, Coulombs, JoulesPerKelvin, JoulesPerKilogram, Kelvin, KilogramMetersSquared, Kilograms,
    KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, PascalSeconds, RadiansPerSecond,
    Seconds, SquareMeters, Volts, WattsPerKelvin,
};

use super::car::{Car, TYRE, dry};
use crate::machines::specs::four_five;

#[cfg(test)]
mod tests;

/// The speed its rolling resistance is read at, m/s.
const CRUISE: f64 = 20.0;
/// Its axles' distance, which a road's grade under it is read over, m.
const BASE: f64 = 3.0;

/// A car standing settled on a level road, for others to be set down as.
pub struct Standing {
    world: Vec<u8>,
    car: Car,
    /// Its frame over the road's point under it.
    frame: Pose,
}

/// A mid-size pickup's body: its bonnet, sides and bed 5.4 × 0.8 × 1.9 m, its cabin 1.8 × 0.65 × 1.65 m on it, their edges rounded to 170 mm.
fn body() -> Shape {
    let boxes = [
        (DVec3::new(0.0, 0.75, 0.0), DVec3::new(5.4, 0.8, 1.9)),
        (DVec3::new(0.3, 1.475, 0.0), DVec3::new(1.8, 0.65, 1.65)),
    ];
    let placed = |(at, size): (DVec3, DVec3)| {
        let panels = Shape::cuboid(size, Meters::new(0.17)).panels;
        panels.into_iter().map(move |p| Panel { centroid: p.centroid + at, ..p })
    };
    Shape { panels: boxes.into_iter().flat_map(placed).collect(), ..Shape::default() }
}

/// Its polar over the wind's yaw, swept at [`CRUISE`] in standard air.
fn polar() -> Option<AeroPolar> {
    let air = (KilogramsPerCubicMeter::new(1.225), PascalSeconds::new(1.789e-5));
    aero_polar(&body(), (72, &[0.0]), (MetersPerSecond::new(CRUISE), air.0, air.1))
}

impl Car {
    /// This car, standing settled on a level road at height 0, its reduced tree worked out once for all that are set
    /// down as it. `None` if its world cannot be saved or it cannot be reduced.
    #[must_use]
    pub fn standing(mut self) -> Option<Standing> {
        self.compile().ok()?;
        let frame = self.motion().0;
        let over = Pose::new(DVec3::Y * frame.position.y, frame.rotation);
        Some(Standing { world: self.world.save().ok()?, frame: over, car: self })
    }

    /// What it is to the statistical world, driven through a six-speed box by MECH-05's 4.5 L diesel swept to its map: its
    /// mass, its wheels' inertia and its tyres' rolling resistance its own, the rest estimates of a mid-size pickup.
    /// `None` if the engine cannot be built.
    #[must_use]
    pub fn archetype(&self) -> Option<Archetype> {
        let (mass, wheels) = self.masses();
        let size = Generated::from(&Designation::parse(TYRE)?, None)?;
        let load = Newtons::new(self.load() / 4.0);
        let warm = Kelvin::new(323.15)?;
        let rolling = size.rolling.coefficient_at(load, size.placard, MetersPerSecond::new(CRUISE), warm);
        let speed = |rpm: f64| RadiansPerSecond::new(rpm * core::f64::consts::PI / 30.0);
        let sweep =
            EngineSweep { speeds: (speed(800.0), speed(2_400.0)), at: 6, racks: 11, loads: 11, hold: (3.0, 2.0) };
        let spec = four_five(None)?;
        let engine = engine_map(&spec, &sweep)?;
        Some(Archetype {
            mass: Kilograms::new(mass),
            tank: None,
            against: Against::Road,
            drive: Drive::Gears,
            wheels: KilogramMetersSquared::new(wheels),
            flywheel: KilogramMetersSquared::new(1.0),
            rolling,
            // All its wheels are driven.
            slip: Some([4.0; 2].map(|n| size.load.slip_stiffness(load, size.placard) * n)),
            treads: Some(Treads { wheels: [4.0; 2], size: [size.width, size.free * 2.0], presses: size.placard }),
            // Its shape's polar has what its drag area would say.
            drag_area: SquareMeters::new(0.0),
            built: Built { shape: Some(polar()?), hull: None },
            radius: self.vehicle.wheels.first()?.radius,
            gears: [4.17, 2.34, 1.52, 1.14, 0.87, 0.69].iter().map(|g| g * 3.0).collect(),
            efficiency: 0.92,
            smoke: engine_smoke(&spec, &sweep, &engine),
            engine,
            braking: MetersPerSecondSquared::new(6.0),
            length: Meters::new(5.5),
            heat_value: JoulesPerKilogram::new(42.8e6),
            charging: Amps::new(60.0),
            alternator: 0.55,
            bus: Volts::new(14.0),
            drawn: Amps::new(25.0),
            capacity: Coulombs::from_amp_hours(70.0),
            heating: JoulesPerKelvin::new(120e3),
            to_coolant: 0.3,
            cooling: (WattsPerKelvin::new(50.0), WattsPerKelvin::new(1_500.0)),
            thermostat: Kelvin::new(363.15)?,
            limits: kn_lod_systems::Limits::default(),
            driver: Driver {
                desired: MetersPerSecond::new(25.0),
                headway: Seconds::new(1.5),
                standstill: Meters::new(2.0),
                accel: MetersPerSecondSquared::new(1.0),
                brake: MetersPerSecondSquared::new(1.5),
            },
        })
    }
}

impl Standing {
    /// The car set down at `along` on `road`, rolling at `speed`. `None` if it cannot be.
    #[must_use]
    pub fn at(&self, road: &Hills, along: Meters, speed: MetersPerSecond) -> Option<Car> {
        let mut car = self.car()?;
        self.set_down(&mut car, road, along, speed).then_some(car)
    }

    /// The car as it stands, to be set down: the work of a while. `None` if its world cannot be read back.
    #[must_use]
    pub fn car(&self) -> Option<Car> {
        Some(self.car.over(kn_physics::World::restore(&self.world).ok()?))
    }

    /// Sets `car`, one of these, whole or reduced, down at `along` on `road`, rolling at `speed`. False if it cannot be.
    pub fn set_down(&self, car: &mut Car, road: &Hills, along: Meters, speed: MetersPerSecond) -> bool {
        let Some(radius) = car.vehicle.wheels.first().map(|w| w.radius) else { return false };
        arrive(&mut car.world, &car.vehicle, (road.pose(along), self.frame), (speed, radius)).is_ok()
    }

    /// How far `car`'s frame is over where it would stand on `road`, m.
    #[must_use]
    pub fn lift(&self, car: &Car, road: &Hills) -> f64 {
        let at = car.motion().0.position;
        let under = road.pose(Meters::new(at.x));
        (at - under.position).dot(under.rotation * DVec3::Y) - self.frame.position.y
    }
}

/// A statistical route laid out straight along `+x`: the dry road it is.
#[derive(Clone, Debug)]
pub struct Hills(pub Ring);

impl Hills {
    /// The road's point at `along`, its `x` axis up the grade under a car there.
    #[must_use]
    pub fn pose(&self, along: Meters) -> Pose {
        kn_couple_lod::on_straight(|s| self.0.height(s), along, Meters::new(BASE))
    }
}

impl Road for Hills {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let near = kn_couple_lod::on_straight(|s| self.0.height(s), Meters::new(at.x), Meters::new(0.02));
        let height = self.0.height(Meters::new(at.x)).value();
        Some(dry(DVec3::new(at.x, height, at.z), near.rotation * DVec3::Y))
    }
}
