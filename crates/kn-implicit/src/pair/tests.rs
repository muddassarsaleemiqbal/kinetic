#![expect(clippy::as_conversions, reason = "test arithmetic on small counts")]

use kn_geom::Shape;
use kn_math::DVec3;

use super::{Boxed, widest};
use crate::tests::body;
use crate::{Model, Settings, Solver};

/// Boxes 1 m apart along an axis, two by two on top of each other: the sweep goes along that axis, and one behind the other they do not
/// all meet.
#[test]
fn boxes_are_swept_along_the_axis_they_are_spread_on() {
    for (k, way) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate() {
        let boxes: Vec<Boxed> = (0..50).map(|i| (i, way * i as f64, way * i as f64 + DVec3::ONE)).collect();
        assert_eq!(widest(&boxes), k);
    }
    assert_eq!(widest(&[]), 0);
}

/// Forty stacks of two loose boxes along x, and the same along z: the boxes that touch are found alike, one contact patch a stack, and
/// each ends as high.
#[test]
fn a_row_of_stacks_finds_the_same_touches_whichever_way_it_runs() {
    let along = |way: DVec3| {
        let mut m = Model::default();
        for i in 0..40_usize {
            for up in 0..2_usize {
                let at = way * (1.5 * i as f64) + DVec3::Y * (0.4 * up as f64);
                let mut b = body(10.0, at, false);
                b.shape = Shape::Box { half_extents: DVec3::splat(0.2) };
                b.inertia = DVec3::splat(10.0 * 0.16 / 6.0);
                b.collides = true;
                m.bodies.push(b);
            }
        }
        let mut s = Solver::new(&m, Settings { gravity: DVec3::ZERO, ..Settings::default() });
        s.step();
        let pairs: Vec<(usize, usize)> = s.pairs.contacts.iter().map(|c| (c.body_a, c.body_b)).collect();
        (pairs, (0..80).map(|i| s.body_pose(i).0.y.to_bits()).collect::<Vec<_>>())
    };
    let (x, z) = (along(DVec3::X), along(DVec3::Z));
    assert_eq!(x, z);
    assert_eq!(x.0, (0..40).flat_map(|i| [(2 * i, 2 * i + 1); 4]).collect::<Vec<_>>());
}
