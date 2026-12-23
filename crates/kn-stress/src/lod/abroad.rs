//! The far world's mixed traffic (`docs/design/lod-systems.md` §3, LOD-16 and LOD-18; plan 1.40): road vehicles, freight
//! trains, ships and light aircraft, each a statistical vehicle on a route of its own kind, as many of each to the
//! thousand at any size and as far apart.

mod fleet;
mod sky;

use kn_lod_systems::{Breach, Puff, Ring, Route, Rubbed, StatAgent, StatWorld, Stranded};
use kn_math::det;
use kn_units::{
    Coulombs, CubicMeters, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians, Seconds,
};

use fleet::{AIRCRAFT, Craft, PICKUP, SHIP, TRAIN, TRUCK};

pub use sky::weathered;

#[cfg(test)]
mod tests;

/// Of every hundred vehicles, how many are trains, ships and aircraft; the rest are on the road, one in five a truck.
const TRAINS: u32 = 1;
const SHIPS: u32 = 5;
const AIRCRAFTS: u32 = 5;
/// The road's lanes, the pickups' three and the trucks', which wants to go slower.
const LANES: u32 = 4;
/// The road's hills and the railway's, m high and km long: steepest 5 % and 0.6 %.
const ROAD: (f64, f64) = (24.0, 3.0);
const RAILWAY: (f64, f64) = (10.0, 10.0);
/// A railway's signalled block, m.
const BLOCK: f64 = 2_000.0;
/// The height aircraft fly at, m, whose air they meet and their engines breathe.
const LEVEL: f64 = 2_000.0;

/// A way `km` long round, its height `rise` m either side over waves about `wave` km long.
fn way(km: u32, (rise, wave): (f64, f64)) -> Option<Ring> {
    let samples = km * 10;
    let waves = (f64::from(km) / wave).max(1.0).round();
    let height = |k: u32| rise * det::sin(core::f64::consts::TAU * waves * f64::from(k) / f64::from(samples));
    Ring::new(Meters::new(100.0), &(0..samples).map(|k| Meters::new(height(k))).collect::<Vec<_>>())
}

/// The mixed world of `hundreds` hundred vehicles. `None` if one of its parts cannot be built.
#[must_use]
pub fn abroad(hundreds: u32) -> Option<StatWorld> {
    let sea = KilogramsPerCubicMeter::new(1_025.0);
    let aloft = kn_atmo::standard(Meters::new(LEVEL), kn_atmo::SurfaceWeather::STANDARD);
    let ground = Kelvin::from_celsius(15.0)?;
    let on_road = 100 - TRAINS - SHIPS - AIRCRAFTS;
    let trucks = on_road / 5;
    let pickups = (on_road - trucks) * hundreds / (LANES - 1);
    // 200 m of lane to a pickup, 20 km of line to a train, 10 km of sea or air to a ship or an aircraft.
    let road = way(pickups / 5 + 1, ROAD)?;
    let kinds = fleet::kinds(aloft.density)?;
    let mut world = StatWorld::new(road, kinds, KilogramsPerCubicMeter::new(1.225), ground);
    let laid = [
        (way(20 * TRAINS * hundreds, RAILWAY)?, KilogramsPerCubicMeter::new(1.225), ground, Some(BLOCK)),
        (way(10 * SHIPS * hundreds, (0.0, 100.0))?, sea, Kelvin::from_celsius(12.0)?, None),
        (way(10 * AIRCRAFTS * hundreds, (0.0, 100.0))?, aloft.density, aloft.temperature, None),
    ];
    for (lane, (ring, medium, ambient, block)) in (LANES..).zip(laid) {
        let route = Route { ring, medium, ambient, block: block.map(Meters::new), soft: Vec::new(), blows: Vec::new() };
        if !world.lay(route, lane..lane + 1) {
            return None;
        }
    }
    let mut id = 0;
    let mut put = |world: &mut StatWorld, lane: u32, kind: &Craft, many: u32| {
        let length = world.route(lane).ring.length().value();
        for k in 0..many {
            world.add(kind.on(id, lane, length * f64::from(k) / f64::from(many)))?;
            id += 1;
        }
        Some(())
    };
    for lane in 0..LANES - 1 {
        put(&mut world, lane, &PICKUP, pickups)?;
    }
    put(&mut world, LANES - 1, &TRUCK, trucks * hundreds)?;
    put(&mut world, LANES, &TRAIN, TRAINS * hundreds)?;
    put(&mut world, LANES + 1, &SHIP, SHIPS * hundreds)?;
    put(&mut world, LANES + 2, &AIRCRAFT, AIRCRAFTS * hundreds)?;
    Some(world)
}

impl Craft {
    /// One of these at `at` m along `lane`, at its speed, its tank full.
    fn on(&self, id: u32, lane: u32, at: f64) -> StatAgent {
        StatAgent {
            id,
            archetype: self.kind,
            lane,
            at: Meters::new(at),
            speed: MetersPerSecond::new(self.speed),
            fuel: Kilograms::new(self.fuel),
            charge: Coulombs::from_amp_hours(40.0),
            engine: Kelvin::STANDARD_AMBIENT,
            odometer: Meters::new(0.0),
            hours: Seconds::new(0.0),
            rubbed: Rubbed::default(),
            puff: Puff::default(),
            wheel: Radians::new(0.0),
            gear: 0,
            stranded: Stranded::No,
            breach: Breach::default(),
            flooded: CubicMeters::new(0.0),
            last: 0,
        }
    }
}
