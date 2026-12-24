//! What rolls is drawn round.

use kn_physics::Shape;
use kn_stress::seen::Moving;
use kn_stress::terrain::benches::{Bench, Wetness};

/// A wheel's body has a square box for its solver, 2 r by 2 r by its width. A second in, none that turns about the third is left for the
/// lab to draw as it is: its bench gives a round wheel for it and says that it is clad. (The loader and its truck are `loader`'s to draw.)
#[test]
fn no_wheel_is_drawn_as_its_solvers_box() {
    let mut square = Vec::new();
    let benches = (1..=20).filter_map(Bench::numbered);
    for bench in benches.filter(|b| !matches!(b, Bench::Loading | Bench::Quarry)) {
        let mut site = bench.build(Wetness::Moist);
        for _ in 0..240 {
            site.step();
        }
        let Moving { tracks, clad, .. } = site.moving();
        let world = &site.world;
        let boxes = world.bodies().filter(|b| !clad.contains(b) && !tracks.iter().any(|t| t.sprockets.contains(b)));
        for body in boxes {
            let (Some(Shape::Box { half_extents: h }), Some(pose)) = (world.shape(body), world.pose(body)) else {
                continue;
            };
            let spin = pose.rotation.inverse() * world.velocity(body).unwrap().1;
            let about = [(h.y - h.z, spin.x), (h.z - h.x, spin.y), (h.x - h.y, spin.z)];
            if about.iter().any(|(apart, rate)| apart.abs() < 1e-9 && rate.abs() > 1.0) {
                square.push((bench, body, h, spin));
            }
        }
    }
    assert!(square.is_empty(), "{square:#?}");
}
