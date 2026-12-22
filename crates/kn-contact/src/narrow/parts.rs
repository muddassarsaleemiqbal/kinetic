//! A pair's points where a side is made of several parts ([`kn_geom::Parts`]): the search meets each part on its own,
//! and this puts the parts' points together as one body's. Each manifold's normal is its part's own face's as for a
//! whole shape ([`super::face_normal`]), a point against a face that another part covers is dropped or turned onto the
//! open face beside it ([`Parts::outward`](kn_geom::Parts::outward)), and the points of every part on one plane are
//! kept as one face's are, so a body of two boxes side by side stands on its own four corners.

use kn_body::{BodyEntry, Pose};
use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::ContactManifold;

use super::skin::{Face, Met, SAME, SAME_NORMAL, thin};
use super::{Side, nearer, refound};

/// The faces a pair touches on, from its manifolds; `relative` is b's pose in a's axes, `reach` how far the search
/// went.
pub(super) fn faces<'a>(
    manifolds: &[ContactManifold<(), ()>],
    (a, b): (&'a BodyEntry, &'a BodyEntry),
    relative: Pose,
    reach: f64,
) -> Vec<Face<'a>> {
    let pos12 = PPose::from_parts(relative.position, relative.rotation);
    let (turn, shapes) = (relative.rotation, (a.collider.as_ref(), b.collider.as_ref()));
    let mut faces: Vec<Face<'_>> = Vec::new();
    for m in manifolds {
        let sides = (Side::of(a, m.subshape1), Side::of(b, m.subshape2));
        let found = m.subshape_pos1().map_or(m.local_n1, |s| s.transform_vector(m.local_n1));
        let mut met = Met::all(m);
        let into_b = |n: DVec3| -(turn.conjugate() * n);
        let flat_a = sides.0.face(met.iter().map(|p| p.local_a));
        let flat_a =
            flat_a.or_else(|| m.points.iter().any(|p| p.fid1.is_face()).then(|| sides.0.flat(found)).flatten());
        let flat_b = sides.1.face(met.iter().map(|p| p.local_b));
        let flat_b = flat_b
            .or_else(|| m.points.iter().any(|p| p.fid2.is_face()).then(|| sides.1.flat(into_b(found))).flatten())
            .map(|n| -(turn * n));
        let normal = nearer(flat_a, flat_b, found);
        if let Some(again) = refound::refound(m, shapes, &pos12, normal, found, reach) {
            met = Met::all(&again);
        }
        for p in met {
            let out = a.parts.as_ref().map_or(Some(normal), |s| s.outward(m.subshape1, p.local_a, normal));
            let out = match (&b.parts, out) {
                (Some(s), Some(n)) => s.outward(m.subshape2, p.local_b, into_b(n)).map(|n| -(turn * n)),
                (_, n) => n,
            };
            if let Some(n) = out {
                join(&mut faces, sides, n, into_b(n), p);
            }
        }
    }
    for f in &mut faces {
        thin(f);
    }
    faces
}

/// Puts a point with its normal (`n` in a's axes, `out_b` out of b in b's) on the face it lies on, or on one of its own.
/// Points of different parts share a face only where both sides are flat.
fn join<'a>(faces: &mut Vec<Face<'a>>, sides: (Side<'a>, Side<'a>), n: DVec3, out_b: DVec3, p: Met) {
    let round = |s: (Side<'_>, Side<'_>)| s.0.curvature(n) > 0.0 || s.1.curvature(out_b) > 0.0;
    let level = |f: &Face<'_>| {
        let same = f.sides == sides || !(round(sides) || round(f.sides));
        let off = f.met.first().map_or(0.0, |q| {
            let [on_a, on_b] = [(p.local_a - q.local_a).dot(n), (p.local_b - q.local_b).dot(out_b)].map(f64::abs);
            kn_math::det::min(on_a, on_b)
        });
        same && (f.normal - n).length() < SAME_NORMAL && off < SAME
    };
    match faces.iter_mut().find(|f| level(f)) {
        Some(f) => {
            if !f.met.iter().any(|q| p.local_a.distance_squared(q.local_a) < SAME * SAME) {
                f.met.push(p);
            }
        }
        None => faces.push(Face { sides, normal: n, met: vec![p] }),
    }
}
