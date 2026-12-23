//! A light aeroplane's wing, held in a wind.

use kn_aero_surface::{Section, Shape, Wing};
use kn_math::DQuat;
use kn_physics::{BodyDesc, Material, Settings, World};
use kn_units::{MetersPerSecond, PascalSeconds};

use super::*;
use crate::body::Medium;

/// A thousand tonnes with an 11 m wing whose tips a gust plucks, in wind at `speed`: the most its tips twist in each half second of three, and whether it held.
fn swings(speed: f64, twists: f64) -> (Vec<f64>, bool) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let heavy = Shape::cuboid(DVec3::splat(1.0), Meters::new(0.5));
    let desc = BodyDesc::dynamic(kn_physics::Shape::cuboid(DVec3::splat(5.0)), Material::STEEL, Pose::IDENTITY);
    let body = world.add_body(&desc).unwrap();
    let wing = Wing::rectangular(Meters::new(11.0), Meters::new(1.5), 12, Section::thin(0.007));
    // The wing's x is downstream and its lift z: here the wind blows along +x and z is up.
    let mut aero = AeroBody::new(body, heavy, vec![Mounted { wing, origin: DVec3::ZERO, turn: DQuat::IDENTITY }]);
    aero.bend(0, Spar { twists, ..LIGHT }, Meters::new(0.6));
    let mut most = Vec::new();
    for half in 0..6 {
        let mut now = 0.0_f64;
        for k in 0..120 {
            let up = if half == 0 && k < 12 { 1.0 } else { 0.0 };
            let medium = Medium {
                wind: DVec3::new(speed, 0.0, up),
                density: KilogramsPerCubicMeter::new(1.225),
                viscosity: PascalSeconds::new(1.8e-5),
                sound: MetersPerSecond::new(340.0),
            };
            assert!(aero.load(&mut world, &medium));
            world.step();
            let twist = aero.bent(0).unwrap().twists().map(|t| t.value().abs());
            now = now.max(twist[0].max(twist[1]));
        }
        most.push(now);
    }
    (most, aero.bent(0).unwrap().broken() == [false; 2])
}

/// A cantilever light aeroplane's wing.
const LIGHT: Spar = Spar {
    mass: 8.0,
    inertia: 0.98,
    axis: 0.35,
    heavy: 0.42,
    bends: 7.2e5,
    twists: 2.35e5,
    damping: 0.01,
    breaks: [0.8, 0.2],
};

/// Sound, a gust's pluck dies away at 100 m/s, past any speed it is flown at. With a seventh of its stiffness in twisting left, as with its skin come loose,
/// each swing at 90 is greater than the last until it breaks; at 45 it is still quiet.
#[test]
fn a_wing_gone_soft_flutters_off() {
    let (sound, holds) = swings(100.0, LIGHT.twists);
    let (slow, still) = swings(45.0, 0.15 * LIGHT.twists);
    let (_, breaks) = swings(90.0, 0.15 * LIGHT.twists);
    println!("sound {sound:?}\nsoft at 45 {slow:?}; soft at 90 holds {breaks}");
    assert!(holds && sound[5] < 0.2 * sound[0]);
    assert!(still && slow[5] < 0.5 * slow[0] && !breaks);
}
