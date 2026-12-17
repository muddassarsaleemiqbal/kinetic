use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};

use super::{ENDS, Lane, RADIUS, ground, vehicle};
use crate::terrain::{Machine, Site};

/// T2's vehicles where its ground is hardest on them, each on its own lane of T2's field, for 10 s (issue #118, §265):
/// onto the loam from the clay at the field's middle, round the half circle on the loam, and off the loam onto the
/// clay. They stay upright and on their paths at 5 m/s.
///
/// What the ground itself tilts them by, from Bekker's rigid wheel (Wong 2008, eq. 4.4; `z ∝ W^(1 / (n + 1/2))`, the
/// wet loam's `n` 0.2, a quarter of 2 t sinking 15 cm into it and 3 cm into the wet clay): onto the loam, the front
/// axle settles 12 cm below the rear over the 2.8 m wheelbase, 2.5°, about twice that while it drops in; round the
/// 8 m half circle at 5 m/s, 0.32 g, 3.9 kN moves from the inner wheels to the outer ones (the turn's force
/// 1 m over the wheels' soles, across a 1.6 m track), sink about 24 cm against 7 cm, and the body rolls 6°, 8° once
/// the roll has moved its weight further out. Past 12°, half as much again, a vehicle is going over. On main they went
/// over, all three: 172°, 27° and 120°.
#[test]
fn t2s_vehicles_stay_upright_onto_round_and_off_the_loam() {
    let mut world = World::new(Settings::default());
    // Where each starts round its loop, m: 72 m crosses onto the loam (x = 100 m) 3 s in; 150 m comes into the half
    // circle on the loam (x = 182 m) 3.6 s in; 262 m crosses off the loam on the way back 2.9 s in.
    let starts = [72.0, 150.0, 262.0];
    let mut bodies = Vec::new();
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    for (n, (z, s)) in (1u32..).zip([10.0, 30.0, 50.0].into_iter().zip(starts)) {
        let lane = Lane { z, ends: ENDS, radius: RADIUS };
        let v = vehicle(&mut world, n, lane, s).unwrap();
        bodies.push((v.body, lane, s));
        machines.push(Box::new(v));
    }
    let mut site = Site::new(world, Terrain::new(ground(1)), Weather::default(), machines);
    let mut worst = [0.0f64; 3];
    for _ in 0..2400u32 {
        let _ = site.step();
        for (w, &(body, _, _)) in worst.iter_mut().zip(&bodies) {
            let up = site.world.pose(body).unwrap().rotation * DVec3::Y;
            *w = w.max(libm::acos(up.y.clamp(-1.0, 1.0)).to_degrees());
        }
    }
    assert!(worst.iter().all(|&w| w < 12.0), "tilted {worst:?} degrees");
    // On their paths: 10 s in, each is where its lane's point is, 2 s of the half-cosine start (5 m) and 8 s at 5 m/s
    // (40 m) round from where it started, within half a metre.
    for &(body, lane, s) in &bodies {
        let p = site.world.pose(body).unwrap().position;
        let (x, z, _, _) = lane.at(s + 45.0);
        let off = libm::hypot(p.x - x, p.z - z);
        assert!(off < 0.5, "{off} m off its path at {p:?}, tilted {worst:?} degrees");
    }
}
