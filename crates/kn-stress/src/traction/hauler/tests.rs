//! The hauler on a haul road.

use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{MacroMap, Strata};

use super::Hauler;
use super::build::MASS;
use crate::terrain::mud::Lane;
use crate::terrain::{Machine, Works};

/// On a quarry's rock floor, let down laden at its speed on its road's straight, it holds 5 m/s within 4 %, bears its
/// whole weight on its six wheels, each bogie's two within a tenth of each other, and goes round a 20 m half circle with
/// its front axle within 0.8 m of the road's middle, folded by the angle its axles' distances give (`sin γ = (l₁ cos γ +
/// l₂) / R`: 14.4°) and up to a fifth more, its bogies' axles 1.7 m apart dragging across the turn.
#[test]
fn a_laden_hauler_folds_round_its_road() {
    let mut world = World::new(Settings::default());
    let rock = Strata::new(&[]);
    let terrain = Terrain::new(MacroMap::flat(0, rock));
    let lane = Lane { z: 0.0, ends: [0.0, 30.0], radius: 20.0 };
    let hauler = Hauler::new(&mut world, 1, (lane, 8.0), super::drive::SPEED).unwrap();
    let mut works = Works::new(terrain, Weather::default(), vec![]);
    let mut hauler = hauler;
    let (mut most, mut folds): (f64, Vec<f64>) = (0.0, Vec::new());
    for step in 0..240 * 14 {
        hauler.prepare(&mut world, works.terrain().world());
        world.step();
        let mut commits = Vec::new();
        hauler.commits(&mut world, works.terrain().world(), &mut commits);
        let _ = works.terrain_mut().step(commits, &Weather::default(), world.settings().step);
        let t = f64::from(step) / 240.0;
        if t < 3.0 {
            continue;
        }
        let pose = world.pose(hauler.front()).unwrap();
        let axle = pose.transform_point(kn_math::DVec3::X * -0.3);
        let (x, z, _, turn) = lane.at(hauler.s);
        most = most.max((axle.x - x).hypot(axle.z - z));
        let speed = world.velocity(hauler.front()).unwrap().0.length();
        assert!((speed - 5.0).abs() < 0.2, "{speed} m/s at {t} s");
        // Well inside the half circle, the fold settled.
        if turn != 0.0 && (62.0..80.0).contains(&hauler.s) {
            folds.push(hauler.fold(&world));
        }
        let loads = hauler.loads();
        let sum: f64 = loads.iter().sum();
        if turn == 0.0 && t < 4.0 {
            assert!((sum / (MASS * 9.81) - 1.0).abs() < 0.1, "{loads:?}");
            for pair in [[2, 3], [4, 5]] {
                let [a, b] = pair.map(|k| loads[k]);
                assert!((a / b - 1.0).abs() < 0.1, "{loads:?}");
            }
        }
    }
    let fold = folds.iter().sum::<f64>() / f64::from(u32::try_from(folds.len()).unwrap());
    let kinematic = 14.35;
    assert!((1.0..1.2).contains(&(fold.abs().to_degrees() / kinematic)), "{} degrees", fold.to_degrees());
    assert!(most < 0.8, "{most} m off its road");
    assert_eq!(world.faults(), 0);
}
