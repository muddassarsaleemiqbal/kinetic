use kn_math::DVec3;

use super::Skin;
use crate::Shape;

/// A 2 × 2 × 1 m block's top cut into four triangles round its middle, the middle `dent` down.
fn pyramid(dent: f64, left_out: usize) -> Skin {
    let at = [(-1.0, -1.0, 0.5), (1.0, -1.0, 0.5), (1.0, 1.0, 0.5), (-1.0, 1.0, 0.5), (0.0, 0.0, 0.5 - dent)]
        .map(|(x, y, z)| DVec3::new(x, y, z));
    let mut triangles = vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]];
    triangles.truncate(4 - left_out);
    Skin::over(&at, &triangles, DVec3::Z, -0.5).unwrap()
}

/// The columns fill the box they stand in, less the pyramid pressed out of it (a third of its base times its depth),
/// and a torn triangle leaves its quarter open.
#[test]
fn the_columns_fill_the_dented_box() {
    let volume = |s: &Skin| s.collider().unwrap().mass_properties(1.0).mass();
    assert!((volume(&pyramid(0.0, 0)) - 4.0).abs() < 1e-9);
    assert!((volume(&pyramid(0.3, 0)) - (4.0 - 4.0 * 0.3 / 3.0)).abs() < 1e-9);
    assert!((volume(&pyramid(0.0, 1)) - 3.0).abs() < 1e-9);
    // Its drawn surface is closed and holds the same: Gauss's theorem over its triangles.
    let drawn = |s: &Skin| s.surface().iter().map(|[a, b, c]| a.dot(b.cross(*c)) / 6.0).sum::<f64>();
    assert!((drawn(&pyramid(0.3, 0)) - 3.6).abs() < 1e-9 && (drawn(&pyramid(0.0, 1)) - 3.0).abs() < 1e-9);
    assert!(pyramid(0.3, 0).fits(&Shape::cuboid(DVec3::new(2.0, 2.0, 1.0))));
    assert!(!pyramid(-0.1, 0).fits(&Shape::cuboid(DVec3::new(2.0, 2.0, 1.0))));
}

/// A direction out of a seam between two columns goes back to the triangle's own; one out of the box's edge or of a hole
/// stands.
#[test]
fn a_seam_never_pushes_sideways() {
    let whole = pyramid(0.0, 0);
    assert_eq!(whole.outward(0, DVec3::X), (DVec3::Z, true));
    assert_eq!(whole.outward(0, -DVec3::Y), (-DVec3::Y, false));
    assert_eq!(whole.outward(0, -DVec3::Z), (-DVec3::Z, false));
    // The first column's side toward the torn one, from (−1, −1) to the middle, looks along (−1, 1).
    let torn = pyramid(0.0, 1);
    let n = DVec3::new(-1.0, 1.0, 0.0).normalize();
    assert!((torn.outward(0, n).0 - n).length() < 1e-12 && !torn.outward(0, n).1);
}
