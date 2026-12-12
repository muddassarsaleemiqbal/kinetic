use kn_body::{BodyEntry, Material, Place, Pose};
use kn_geom::{Shape, collider};
use kn_math::{DQuat, DVec3};

use crate::{ContactSet, Now, narrow_phase};

fn body(shape: Shape) -> BodyEntry {
    BodyEntry { collider: collider(&shape), shape, material: Material::STEEL, place: Place::Removed, rider: None }
}

fn now(pose: Pose, shape: &Shape) -> Now {
    Now { pose: Some(pose), reach: shape.local_half_extents().length(), tree: Some(0), awake: true, ..Now::default() }
}

/// The world friction impulse of each point: its two kept impulses along the solvers' tangents.
fn friction(set: &ContactSet) -> Vec<DVec3> {
    set.points().iter().map(crate::ContactPoint::friction).collect()
}

/// A kept point's friction impulse keeps its direction in the world when its normal crosses the tangent basis's
/// seam. The tangents are a function of the normal (Duff et al., "Building an orthonormal basis, revisited", 2017,
/// as glam's `any_orthonormal_vector`), which jumps where the normal's z changes sign: a normal tilted 30° in the
/// x-y plane, as on a member of scene G's arms bent down about z, turns its tangents 60° there. Kept as two numbers
/// along the old tangents, the impulse warm-started the next step 60° off, a kick to a body at rest.
#[test]
fn a_kept_points_friction_keeps_its_direction_across_the_tangent_seam() {
    let slab = Shape::cuboid(DVec3::new(2.0, 0.2, 2.0));
    let block = Shape::cuboid(DVec3::splat(0.2));
    let bodies = [body(slab), body(block)];
    let tilt = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_6);
    // The whole rig, turned by `e` about x: the block rests on the slab's top face.
    let poses = |e: f64| {
        let turn = DQuat::from_rotation_x(e) * tilt;
        let up = turn * DVec3::Y;
        [Pose::new(DVec3::ZERO, turn), Pose::new(up * 0.1999, turn)]
    };
    let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
    let step = |contacts: &mut ContactSet, spare: &mut ContactSet, e: f64| {
        let [pa, pb] = poses(e);
        let now = [now(pa, &slab), now(pb, &block)];
        narrow_phase(contacts, spare, &[(0, 1)], &now, &bodies, 1.0 / 60.0);
    };
    step(&mut contacts, &mut spare, 1e-9);
    assert!(contacts.points().len() >= 3, "{:?}", contacts.points());
    assert!(contacts.points().iter().all(|p| p.normal.z > 0.0));
    for (k, p) in contacts.points_mut().iter_mut().enumerate() {
        p.lambda_n = 1.0;
        p.lambda_t = [0.3, 0.1 * f64::from(u32::try_from(k).unwrap())];
    }
    let before = friction(&contacts);
    step(&mut contacts, &mut spare, -1e-9);
    assert!(contacts.points().iter().all(|p| p.normal.z < 0.0));
    let after = friction(&contacts);
    assert_eq!(before.len(), after.len());
    for (b, a) in before.iter().zip(&after) {
        assert!((*a - *b).length() < 1e-6, "friction {b} became {a}");
    }
}

/// Whether `p` is inside the convex polygon of `kept` points (in the plane z = 0, any order), to `1e-12`.
fn inside(kept: &[DVec3], p: DVec3) -> bool {
    // A point is in the hull of a set iff it is on the inner side of every line through two of them with all the
    // others on one side.
    let n = kept.len();
    for i in 0..n {
        for j in 0..n {
            if i == j {
                continue;
            }
            let (a, b) = (kept[i], kept[j]);
            let side = |q: DVec3| (b - a).cross(q - a).z;
            if kept.iter().all(|&q| side(q) >= -1e-12) && side(p) < -1e-12 {
                return false;
            }
        }
    }
    true
}

/// The round 15 review's risk 7: a square face [−1, 1]² clipped by a support edge x − y ≤ 1 rests on the pentagon
/// (−1, −1), (1, 1), (−1, 1), (1, 0), (0, −1), all at one depth. A load through (0.45, −0.45) is inside it, but outside
/// every four of its corners: kept to four, the contact could not balance it without tipping. The kept points' hull
/// must hold every point of the candidates' hull.
#[test]
fn pruning_keeps_the_whole_support() {
    let points = [
        DVec3::new(-1.0, -1.0, 0.0),
        DVec3::new(1.0, 1.0, 0.0),
        DVec3::new(-1.0, 1.0, 0.0),
        DVec3::new(1.0, 0.0, 0.0),
        DVec3::new(0.0, -1.0, 0.0),
    ];
    let candidates: Vec<usize> = (0..points.len()).collect();
    let kept = super::pruned(&candidates, |i| points.get(i).map(|&p| (p, 0.0, true)), DVec3::Z);
    let at: Vec<DVec3> = kept.iter().map(|&i| points[i]).collect();
    assert!(inside(&at, DVec3::new(0.45, -0.45, 0.0)), "kept {kept:?}: the load at (0.45, −0.45) is outside them");
}

/// An unknown-feature point (parry's distance witness) is kept where it stands outside the clipped points' hull, deeper
/// or not, and dropped where it lies on it, as on a wheel's rim edge (#82): a unit square's four clipped corners with a
/// witness 0.2 outside one side, and again with it on that side.
#[test]
fn a_witness_is_kept_only_outside_the_clipped_hull() {
    let square = [
        DVec3::new(-1.0, -1.0, 0.0),
        DVec3::new(1.0, -1.0, 0.0),
        DVec3::new(1.0, 1.0, 0.0),
        DVec3::new(-1.0, 1.0, 0.0),
    ];
    for (witness, kept_it) in [(DVec3::new(1.2, 0.3, 0.0), true), (DVec3::new(1.0, 0.3, 0.0), false)] {
        let at = |i: usize| match i {
            4 => Some((witness, -0.01, false)),
            _ => square.get(i).map(|&p| (p, 0.0, true)),
        };
        let kept = super::pruned(&[0, 1, 2, 3, 4], at, DVec3::Z);
        assert_eq!(kept.contains(&4), kept_it, "witness at {witness}: kept {kept:?}");
        assert!(kept.starts_with(&[0, 1, 2, 3]), "witness at {witness}: kept {kept:?}");
    }
}

/// A 16-gon of support (a cylinder's end face) keeps eight points, every other vertex, holding 90 % of its area.
#[test]
fn a_polygon_past_eight_corners_keeps_eight() {
    let corners: Vec<DVec3> = (0..16)
        .map(|k| {
            let a = core::f64::consts::TAU * f64::from(k) / 16.0;
            DVec3::new(a.cos(), a.sin(), 0.0)
        })
        .collect();
    let candidates: Vec<usize> = (0..16).collect();
    let kept = super::pruned(&candidates, |i| corners.get(i).map(|&p| (p, 0.0, true)), DVec3::Z);
    assert_eq!(kept.len(), 8, "kept {kept:?}");
    let area = |idx: &[usize]| {
        let k = idx.len();
        (0..k).map(|j| corners[idx[j]].cross(corners[idx[(j + 1) % k]]).z).sum::<f64>() * 0.5
    };
    assert!(area(&kept) / area(&candidates) > 0.9, "kept {kept:?}: {} of the area", area(&kept) / area(&candidates));
}
