//! Boxes with a dented face ([`crate::Skin`]) in the world.

use kn_math::DVec3;
use kn_units::Meters;

use super::sixtieth;
use crate::{BodyDesc, BodyId, Material, Pose, Settings, Shape, Skin, World};

/// A net of `cells` × `cells` over the top of a 6 × 1 × 6 m block, its vertices from `from` to `to` cells across `down`
/// lower.
fn top(cells: u32, (from, to): (u32, u32), down: f64) -> Skin {
    let across = |i: u32| 6.0 * f64::from(i) / f64::from(cells) - 3.0;
    let dented = |i: u32| (from..to).contains(&i);
    let mut at = Vec::new();
    let mut triangles = Vec::new();
    let id = |i: u32, j: u32| usize::try_from(j * (cells + 1) + i).unwrap();
    for j in 0..=cells {
        for i in 0..=cells {
            let y = if dented(i) && dented(j) { 0.5 - down } else { 0.5 };
            at.push(DVec3::new(across(i), y, across(j)));
            if i < cells && j < cells {
                triangles.push([id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
                triangles.push([id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
    }
    Skin::over(&at, &triangles, DVec3::Y, -0.5).unwrap()
}

/// The block fixed, and `shape` of steel on it moving at `velocity`.
fn on_block(shape: Shape, velocity: DVec3) -> (World, BodyId, BodyId) {
    let mut w = World::new(Settings::default());
    let block = Shape::cuboid(DVec3::new(6.0, 1.0, 6.0));
    let ground = w.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::IDENTITY)).unwrap();
    let height = 0.5 + shape.local_half_extents().y;
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(-2.0, height, 0.1)));
    desc.velocity = velocity;
    let body = w.add_body(&desc).unwrap();
    (w, ground, body)
}

/// A crate sliding across a whole skin's seams never catches on one: it stops where it does on a plain box, `v²/(2 μ g)`
/// on, unturned.
#[test]
fn a_crate_slides_over_a_whole_skin_as_over_a_box() {
    let ends = [false, true].map(|skinned| {
        let (mut w, ground, body) = on_block(Shape::cuboid(DVec3::new(0.5, 0.3, 0.4)), DVec3::X * 3.0);
        assert!(!skinned || w.set_skin(ground, Some(top(10, (0, 0), 0.0))));
        for _ in 0..90 {
            sixtieth(&mut w);
        }
        w.pose(body).unwrap()
    });
    let [plain, skinned] = ends;
    let far = 3.0 * 3.0 / (2.0 * Material::STEEL.friction * 9.806_65);
    assert!((plain.position.x + 2.0 - far).abs() < 0.02 * far, "{plain:?} against {far}");
    assert!((skinned.position - plain.position).length() < 1e-4, "{skinned:?} against {plain:?}");
    assert!(skinned.rotation.dot(plain.rotation).abs() > 1.0 - 1e-9);
}

/// A crate asleep on the block is let down when the face under it is pushed in, and stands on the dent's floor.
#[test]
fn a_dent_under_a_sleeping_crate_lets_it_down() {
    let (mut w, ground, body) = on_block(Shape::cuboid(DVec3::splat(0.3)), DVec3::ZERO);
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(body));
    // The cells from 0.6 to 3 m across, its place among them, 0.1 m down.
    assert!(w.set_skin(ground, Some(top(10, (1, 9), 0.1))));
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    let y = w.pose(body).unwrap().position.y;
    assert!((y - 0.55).abs() < 1e-3, "the crate stands at {y}");
    // A skin that leaves the box, or one on a ball, is refused.
    assert!(!w.set_skin(ground, Some(top(10, (1, 9), -0.1))));
    let ball = BodyDesc::dynamic(Shape::Sphere { radius: Meters::new(3.0) }, Material::WOOD, Pose::at(DVec3::Y * 9.0));
    let ball = w.add_body(&ball).unwrap();
    assert!(!w.set_skin(ball, Some(top(10, (0, 0), 0.0))));
}
