//! A pair's points where a side is made of several parts ([`kn_geom::Parts`]): the search meets each part on its own,
//! and this puts the parts' points together as one body's. Each manifold's normal is its part's own face's as for a
//! whole shape ([`super::face_normal`]), a point against a face that another part covers is dropped or turned onto the
//! open face beside it ([`Parts::outward`](kn_geom::Parts::outward)), and the points of every part on one plane are
//! kept as one face's are, so a body of two boxes side by side stands on its own four corners. A part that reaches a little nearer the other
//! body than those round it, a boat's keel under her bottom, is inside their corners and yet is what she stands on: it keeps points of its own
//! ([`proud`]).

use kn_body::{BodyEntry, Pose};
use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::ContactManifold;

use super::skin::{Face, Met, SAME, SAME_NORMAL, thin};
use super::{Side, nearer, refound};

/// How much nearer than the face round it a point has to stand to be a part of its own that stands out, m: a hundredth of what a search
/// looks ahead by, and far under what anything is built to.
const PROUD: f64 = 1e-4;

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
    let mut at = 0;
    while let Some(f) = faces.get_mut(at) {
        let all = f.met.clone();
        thin(f);
        let apart = |p: &Met| (relative.transform_point(p.local_b) - p.local_a).dot(f.normal);
        let met = proud(&all, &f.met, f.normal, apart);
        if !met.is_empty() {
            let own = Face { sides: f.sides, normal: f.normal, met };
            faces.push(own);
        }
        at += 1;
    }
    faces
}

/// The points of `all` that stand nearer the other body than the points `kept` as their face's corners do there, by `apart`: between corners
/// a flat face lies on the straight line, so what is nearer than that is no part of it. `n` is the face's normal.
fn proud(all: &[Met], kept: &[Met], n: DVec3, apart: impl Fn(&Met) -> f64) -> Vec<Met> {
    if all.len() == kept.len() {
        return Vec::new();
    }
    let (u, v) = n.normalize_or(DVec3::Z).any_orthonormal_pair();
    let flat = |p: &Met| [p.local_a.dot(u), p.local_a.dot(v), apart(p)];
    let corners: Vec<[f64; 3]> = kept.iter().map(flat).collect();
    let nearer = |p: &&Met| {
        let p = flat(p);
        let mut face = f64::INFINITY;
        for (i, a) in corners.iter().enumerate() {
            for (j, b) in corners.iter().enumerate().skip(i + 1) {
                for c in corners.iter().skip(j) {
                    face = kn_math::det::min(face, under([a, b, c], &p).unwrap_or(f64::INFINITY));
                }
            }
        }
        face.is_finite() && p[2] < face - PROUD
    };
    all.iter().filter(nearer).copied().collect()
}

/// How far apart the bodies are at `p`'s place on the triangle `corners`, each a place in the plane and how far apart they are there; `None`
/// where that is outside it. Two corners the same are a line.
fn under([a, b, c]: [&[f64; 3]; 3], p: &[f64; 3]) -> Option<f64> {
    let to = |q: &[f64; 3]| (q[0] - a[0], q[1] - a[1]);
    let ((bx, by), (cx, cy), (px, py)) = (to(b), to(c), to(p));
    let twice = bx * cy - by * cx;
    if twice.abs() > SAME * SAME {
        let (s, t) = ((px * cy - py * cx) / twice, (bx * py - by * px) / twice);
        let inside = s >= -SAME && t >= -SAME && s + t <= 1.0 + SAME;
        return inside.then_some(a[2] + s * (b[2] - a[2]) + t * (c[2] - a[2]));
    }
    let long = bx * bx + by * by;
    if long <= SAME * SAME {
        return None;
    }
    let s = (px * bx + py * by) / long;
    let off = kn_math::det::hypot(px - s * bx, py - s * by);
    (off < SAME && (0.0..=1.0).contains(&s)).then_some(a[2] + s * (b[2] - a[2]))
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
