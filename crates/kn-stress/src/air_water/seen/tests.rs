use core::f64::consts::TAU;

use kn_hydro::{BSeries, Screw};
use kn_math::{DQuat, DVec3};
use kn_physics::Pose;
use kn_units::Meters;

use super::super::crew::Scene;
use super::super::{Boat, aw1, aw2, aw3, aw4, aw5};
use super::screw;

/// The workboat's three-bladed screw.
const OPEN: Screw = Screw::Open(BSeries { diameter: Meters::new(0.6), pitch_ratio: 1.0, area_ratio: 0.55, blades: 3 });

/// A screw turned a right-handed quarter has its first blade where the hand has it, and each blade's face is a stretch of the helix
/// that goes a pitch ahead a turn: it slides along its own face as it bores.
#[test]
fn a_screws_blades_lie_on_its_helix() {
    let shaft = Pose::new(DVec3::new(1.0, 2.0, 3.0), DQuat::from_rotation_y(0.4));
    let turned = screw(OPEN, shaft, 0.25 * TAU, 9.0);
    assert_eq!(turned.blades.len(), 3);
    let ahead = shaft.rotation * DVec3::X;
    let (_, first) = turned.blades[0];
    let out = (first.position - shaft.position).normalize();
    assert!((out - shaft.rotation * DVec3::Z).length() < 1e-12, "{out}");
    for (_, blade) in turned.blades {
        let out = blade.rotation * DVec3::X;
        // A turn's worth of way at 0.7 of the radius: 0.7 π of the diameter round, a pitch ahead.
        let bores = ahead.cross(out) * (0.7 * core::f64::consts::PI) + ahead;
        assert!(bores.normalize().dot(blade.rotation * DVec3::Z).abs() < 1e-12);
    }
}

/// How far each of a scene's sweeps, plates and wheels turned over a frame.
fn turned(scene: &mut Scene) -> [Vec<f64>; 3] {
    let places = |scene: &Scene| {
        let seen = scene.seen();
        [
            seen.sweeps.iter().map(|s| s.blades[0].1.rotation).collect::<Vec<_>>(),
            seen.plates.iter().map(|p| p.1.rotation).collect(),
            seen.wheels.iter().map(|w| w.place.rotation).collect(),
        ]
    };
    // The first step sets the wheels rolling.
    let _ = scene.step();
    let before = places(scene);
    for _ in 0..4 {
        let _ = scene.step();
    }
    let after = places(scene);
    core::array::from_fn(|k| before[k].iter().zip(&after[k]).map(|(b, a)| b.angle_between(*a)).collect())
}

/// Every blade, rudder and wheel of the monster scenes is there to draw and none stands still: the trucks' wheels go round at the road's
/// speed over their radius, the aircraft's propellers and the helicopters' two rotors at their shafts'.
#[test]
fn nothing_a_craft_moves_stands_still() {
    // Boats: two screws and two rudders on the three workboats in five, one of each on the trawlers.
    let mut boats = aw1(1);
    let [screws, rudders, wheels] = turned(&mut boats);
    assert_eq!((screws.len(), rudders.len(), wheels.len()), (160, 160, 0));
    assert!(screws.iter().all(|t| *t > 0.05), "{screws:?}");
    // The ship: four screws, two rudders.
    let mut ship = aw2(1);
    let [screws, rudders, _] = turned(&mut ship);
    assert_eq!((screws.len(), rudders.len()), (4, 2));
    assert!(screws.iter().all(|t| *t > 0.05), "{screws:?}");
    let [rotors, ..] = turned(&mut aw3(1));
    assert_eq!(rotors.len(), 100);
    assert!(rotors.iter().all(|t| *t > 0.05), "{rotors:?}");
    let [propellers, _, wheels] = turned(&mut aw5(1));
    assert_eq!((propellers.len(), wheels.len()), (20, 60));
    assert!(propellers.iter().all(|t| *t > 0.05), "{propellers:?}");
    let mut trucks = aw4(1);
    let [_, _, wheels] = turned(&mut trucks);
    assert_eq!(wheels.len(), 400);
    // On 0.4 m for a sixtieth of a second at 12 m/s, or at 2.5 those that start in the river.
    assert!(wheels.iter().all(|t| (t - 0.5).abs() < 0.01 || (t - 0.104).abs() < 0.01), "{wheels:?}");
}

/// A boat's rudder is drawn with its stock where the physics has it and turned by the helm's own angle.
#[test]
fn a_rudder_shows_the_helm() {
    let mut scene = Scene::new(None);
    let world = scene.world_mut();
    let mut boat = Boat::launch(world, super::super::Class::Trawler, DVec3::ZERO, 0.0, false).expect("a trawler");
    let still = |_: DVec3| Meters::new(0.0);
    // Ten degrees off its course.
    boat.heading = 0.17;
    for _ in 0..240 {
        let _ = boat.load(world, &still, kn_couple_air_water::Swell::CALM, kn_units::Seconds::new(1.0 / 240.0));
    }
    let angle = boat.rudders.angle();
    let hull = world.pose(boat.body()).expect("afloat").rotation;
    let (_, blade) = boat.rudders.seen(world)[0];
    assert!(angle.abs() > 0.02, "{angle}");
    // Its chord runs aft, over to the side the head turns to: port, `-z`, for a positive angle.
    let chord = hull.inverse() * (blade.rotation * DVec3::X);
    assert!(((-chord.z).atan2(-chord.x) - angle).abs() < 1e-9, "{chord} at {angle}");
}
