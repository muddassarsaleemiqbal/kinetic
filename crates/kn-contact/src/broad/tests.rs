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
        Bounds { min: at - DVec3::ONE, max: at + DVec3::ONE }.for_each_cell(0, |_| cells += 1);
        assert!((1..=64).contains(&cells), "{cells} at {far}");
    }
}

/// Bodies of every size from a pebble to a ship, some of them still, some falling, spinning and flying, over several searches: the candidates are those that
/// each two bodies' own sweeps make, whichever cells they stand in, and none left out comes within the margin of the other along its path.
#[test]
fn the_grid_finds_every_pair_that_two_sweeps_make() {
    let mut seed = 11_u64;
    let mut draw = || {
        seed = seed.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(0x1405_7B7E_F767_814F);
        f64::from(u32::try_from(seed >> 32).unwrap()) / f64::from(1_u32 << 31) - 1.0
    };
    let dt = 1.0 / 60.0;
    let (mut bodies, mut nows) = (Vec::new(), Vec::new());
    for k in 0..300 {
        // 5 cm to 60 m, most of them small.
        let long = 0.05 * 1200_f64.powf((0.5 + 0.5 * draw()).powi(4));
        let shape = Shape::cuboid(DVec3::new(long, long * (0.6 + 0.4 * draw()), long * (0.6 + 0.4 * draw())) * 0.5);
        let mut entry = crate_box().1;
        (entry.collider, entry.shape) = (collider(&shape), shape);
        let mut v3 = |by: f64| DVec3::new(draw(), draw(), draw()) * by;
        let pose = Pose::new(v3(12.0), DQuat::from_scaled_axis(v3(3.0)));
        let mut n = read(&shape, pose, v3(30.0) + DVec3::Y * -40.0);
        (n.w, n.awake) = (v3(8.0), k % 3 != 0);
        if !n.awake {
            (n.v, n.w) = (DVec3::ZERO, DVec3::ZERO);
        }
        bodies.push(entry);
        nows.push(n);
    }
    let mut broad = Broad::default();
    let (mut now, mut found) = (Vec::new(), 0);
    for search in 0..6 {
        broad.refresh(&mut now, (&bodies, &[]), 0, dt, |b| nows[b]);
        let pairs = broad.pairs(&now, &[], &[], &[]);
        let mut every = Vec::new();
        for a in 0..bodies.len() {
            for b in a + 1..bodies.len() {
                if broad.tight_overlap(a, b) {
                    every.push((a, b));
                    continue;
                }
                for k in 0..=4 {
                    let t = dt * f64::from(k) / 4.0;
                    let at = |i: usize| {
                        let (p, n) = (nows[i].pose.unwrap(), nows[i]);
                        let turned = DQuat::from_scaled_axis(n.w * t) * p.rotation;
                        Bounds { min: p.position + n.v * t, max: p.position + n.v * t }.grown_to(&bodies[i], turned)
                    };
                    assert!(
                        !at(a).grown(0.5 * MARGIN - 1e-9).overlaps(&at(b).grown(0.5 * MARGIN - 1e-9)),
                        "{a} meets {b}"
                    );
                }
            }
        }
        assert_eq!(pairs, every, "search {search}");
        found += pairs.len();
        for n in nows.iter_mut().filter(|n| n.awake) {
            let p = n.pose.unwrap();
            n.pose = Some(Pose::new(p.position + n.v * dt, DQuat::from_scaled_axis(n.w * dt) * p.rotation));
        }
    }
    assert!(found > 3000, "{found}");
}

impl Bounds {
    /// A point's as the bounds of `body` turned as `turn` about it.
    fn grown_to(self, body: &BodyEntry, turn: DQuat) -> Self {
        let r = kn_math::DMat3::from_quat(turn);
        let half =
            kn_math::DMat3::from_cols(r.x_axis.abs(), r.y_axis.abs(), r.z_axis.abs()) * body.shape.local_half_extents();
        Self { min: self.min - half, max: self.max + half }
    }
}
