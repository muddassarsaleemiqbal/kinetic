use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Meters, MetersPerSecond, Seconds};
use kn_weather::{Burst, WeatherWorld};

use super::*;
use crate::weather::Scenario;

/// Two pickups driving east at 15 m/s at the middle of a map 8 km across.
struct Rig {
    weather: WeatherWorld,
    from: f64,
    world: World,
    feed: Feed,
    cabs: Cabs,
}

impl Rig {
    fn new(scenario: Scenario) -> Self {
        let mut world = World::new(Settings::default());
        let size = DVec3::new(4.6, 0.9, 1.8);
        let mut drive = |z: f64| {
            let pose = Pose::new(DVec3::new(4_000.0, 1.0, z), kn_math::DQuat::IDENTITY);
            let desc = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, pose);
            (world.add_body(&BodyDesc { velocity: DVec3::X * 15.0, ..desc }).unwrap(), size)
        };
        let vehicles = [drive(4_000.0), drive(4_010.0)];
        let feed = Feed::new(Meters::new(0.0), Meters::new(8_000.0), kn_weather_surface::Road::default());
        let cabs = Cabs::new(&vehicles, 2);
        Self { weather: scenario.world(16, 0x5EED), from: scenario.start().value(), world, feed, cabs }
    }

    /// `seconds` of the weather as it stands at the start, the drivers' switches and the wipers going.
    fn run(&mut self, seconds: std::ops::Range<u32>) -> Vec<Driven> {
        for second in seconds {
            let now = Seconds::new(self.from + f64::from(second));
            self.cabs.stand(&self.weather, now, (&self.world, &self.feed));
            for step in 0..240 {
                self.cabs.step(u64::from(second) * 240 + step);
            }
        }
        self.cabs.readings().collect()
    }
}

/// Two minutes in a midwinter's blizzard: their cabs are warm, their lamps lit and their wipers going, and the snow is on its way into their
/// filters. Saved after one minute and read back, they are bit for bit the same after the other.
#[test]
fn a_blizzard_reaches_the_vehicles_that_drive_in_it() {
    let mut rig = Rig::new(Scenario::Blizzard);
    let _ = rig.run(0..60);
    let bytes = rig.cabs.save().unwrap();
    let driven = rig.run(60..120);
    println!("{driven:?}");
    let [filament, diode] = driven.as_slice() else { panic!("{driven:?}") };
    assert!(filament.lamps == (true, true) && diode.lamps == (false, true), "{driven:?}");
    assert!(filament.cab.value() > 278.0 && filament.wipes.0 > 20.0 && !filament.wipes.2, "{filament:?}");
    assert!(diode.throws <= filament.throws && filament.filter > 1.0, "{driven:?}");
    let mut back = Rig::new(Scenario::Blizzard);
    back.cabs.load(&bytes).unwrap();
    assert_eq!(back.run(60..120), driven);
}

/// A minute under a storm's shaft of 50 mm hail dents both and breaks their windscreens.
#[test]
fn hail_dents_what_drives_through_it() {
    let mut rig = Rig::new(Scenario::Thunderstorm);
    let still = MetersPerSecond::new(0.0);
    rig.weather.let_fall(Burst {
        east: Meters::new(4_000.0),
        north: Meters::new(4_000.0),
        born: Seconds::new(rig.from - 150.0),
        peak: MetersPerSecond::new(10.0),
        moves: (still, still),
        hail: Meters::new(0.05),
    });
    let driven = rig.run(0..60);
    println!("{driven:?}");
    assert!(driven.iter().all(|d| d.hail.0 > 0 && d.hail.1.value() > 1e-4 && d.hail.2 && d.sees < 1.0), "{driven:?}");
}
