use kn_body::{BodyEntry, Material, Place, Pose};
use kn_geom::{Shape, collider};
use kn_math::{DQuat, DVec3};

use super::{Bounds, Broad};
use crate::Now;
use crate::narrow::MARGIN;

/// A 0.4 m box.
fn crate_box() -> (Shape, BodyEntry) {
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let entry = BodyEntry {
        skin: None,
        parts: None,
        film: kn_body::Film::DRY,
        push_out: None,
        collider: collider(&shape),
        shape,
        material: Material::WOOD,
        place: Place::Removed,
        rider: None,
    };
    (shape, entry)
}

/// The box as the search reads it: at `pose`, moving at `v`.
fn read(shape: &Shape, pose: Pose, v: DVec3) -> Now {
    Now {
        pose: Some(pose),
        v,
        reach: shape.local_half_extents().length(),
        tree: Some(0),
        awake: true,
        ..Now::default()
    }
}

/// A search with contacts found every four 240 Hz steps, the box at the origin moving at `v`.
fn searched(v: DVec3) -> (Broad, Shape, BodyEntry, f64) {
    let (shape, entry) = crate_box();
    let span = 4.0 / 240.0;
    let mut broad = Broad::default();
    let mut now = Vec::new();
    broad.refresh(&mut now, (core::slice::from_ref(&entry), &[]), 0, span, |_| read(&shape, Pose::default(), v));
    (broad, shape, entry, span)
}

/// A resting box that has crept a tenth of a millimetre and tilted a milliradian since the search, still at rest, has
/// not escaped: its box swept over the coming step (at no speed) stays inside the bounds the search gave it, so no
/// pair the search did not find can touch it before the next. Read with its box grown by half the speculative margin,
/// it escaped, and a settled pile searched again at every creep (decisions §59).
#[test]
fn a_resting_body_that_creeps_has_not_escaped() {
    let (broad, shape, entry, _) = searched(DVec3::ZERO);
    let step = 1.0 / 240.0;
    let pose = Pose::new(DVec3::new(1e-4, 0.0, 0.0), DQuat::from_rotation_z(1e-3));
    assert!(!broad.escaped(0, &entry, &read(&shape, pose, DVec3::ZERO), step, step));
}

/// A box moving at 1 m/s along x as the search read it keeps to its path, so the path test never fires; its bounds
/// reach `0.2 + MARGIN/2 + 1 m/s × span` = 0.2267 m out. At 20 mm along it, its box swept over the coming step reaches
/// 0.2242 m: inside. At 23 mm it would reach 0.2272 m, past the bounds: it has escaped, and the contacts are found
/// again before the step is solved.
#[test]
fn a_body_whose_swept_box_would_leave_its_bounds_has_escaped() {
    let v = DVec3::X;
    let (broad, shape, entry, span) = searched(v);
    let step = 1.0 / 240.0;
    assert!((0.2 + 0.5 * MARGIN + span - 0.22667).abs() < 1e-4);
    let at = |x: f64| read(&shape, Pose::at(DVec3::X * x), v);
    assert!(!broad.escaped(0, &entry, &at(0.020), 0.020, step), "within its bounds");
    assert!(broad.escaped(0, &entry, &at(0.023), 0.023, step), "its swept box leaves its bounds");
}

/// A box flung out past where a cell and the next are one number still covers a number of cells that ends.
#[test]
fn a_box_out_of_all_measure_covers_cells_that_end() {
    for far in [1e3, 1e16, -1e17, 1e300, f64::INFINITY] {
        let at = DVec3::new(far, -far, 0.5 * far);
        let mut cells = 0;
        Bounds { min: at - DVec3::ONE, max: at + DVec3::ONE }.for_each_cell(|_| cells += 1);
        assert!((1..=64).contains(&cells), "{cells} at {far}");
    }
}
