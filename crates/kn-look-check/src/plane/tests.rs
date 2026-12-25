//! Two boxes with their tops in one plane are found, and boxes that only touch are not.

use kn_math::DVec3;

use super::{Triangle, over};

/// A box's twelve triangles, facing out.
fn cube(at: DVec3, half: DVec3) -> Vec<Triangle> {
    let mut out = Vec::new();
    for axis in 0..3 {
        for way in [-1.0, 1.0] {
            let n = DVec3::from_array(core::array::from_fn(|i| if i == axis { way } else { 0.0 }));
            let u = DVec3::from_array(core::array::from_fn(|i| if i == (axis + 1) % 3 { 1.0 } else { 0.0 }));
            let v = n.cross(u);
            let corner = |a: f64, b: f64| at + (n + u * a + v * b) * half;
            let [p, q, r, s] = [corner(-1.0, -1.0), corner(1.0, -1.0), corner(1.0, 1.0), corner(-1.0, 1.0)];
            out.extend([[p, q, r], [p, r, s]]);
        }
    }
    out
}

fn shared(a: &[Triangle], b: &[Triangle]) -> f64 {
    a.iter().flat_map(|t| b.iter().map(|u| over(*t, *u, false))).sum()
}

#[test]
fn tops_in_one_plane_are_found_with_how_much_they_share() {
    let a = cube(DVec3::ZERO, DVec3::new(0.5, 0.5, 0.5));
    let b = cube(DVec3::new(0.3, 0.2, 0.2), DVec3::new(0.5, 0.3, 0.5));
    // The tops are both at 0.5 and share 0.7 by 0.8 m.
    assert!((shared(&a, &b) - 0.56).abs() < 1e-9, "{}", shared(&a, &b));
    // A tenth of a millimetre between them is still too little, a millimetre is enough.
    let lifted = |by: f64| cube(DVec3::new(0.3, 0.2 + by, 0.2), DVec3::new(0.5, 0.3, 0.5));
    assert!(shared(&a, &lifted(1e-4)) > 0.5);
    assert_eq!(shared(&a, &lifted(1e-3)).to_bits(), 0.0_f64.to_bits());
}

#[test]
fn boxes_that_stand_on_and_beside_each_other_are_not() {
    let half = DVec3::splat(0.5);
    let a = cube(DVec3::ZERO, half);
    for at in [DVec3::Y, DVec3::X, DVec3::new(1.0, 0.0, 0.4)] {
        assert_eq!(shared(&a, &cube(at, half)).to_bits(), 0.0_f64.to_bits(), "{at}");
    }
}
