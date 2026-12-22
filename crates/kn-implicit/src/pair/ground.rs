//! Loose bodies' contacts with the static upward surfaces.

use kn_geom::Shape;
use kn_math::{DVec3, det};

use super::PairContact;
use super::warm::warm_lookup;
use crate::body::Body;
use crate::rows::Surface;
/// Static upward-surface contacts for a loose body `bi`.
pub(super) fn collect_loose_ground(
    bi: usize,
    b: &Body,
    surfaces: &[Surface],
    margin: f64,
    h: f64,
    old: &[PairContact],
    out: &mut Vec<PairContact>,
) {
    let (t1, t2) = (DVec3::X, DVec3::Z);
    for p in &b.pieces {
        let at = b.x + b.q * p.at;
        let rot = b.q * p.rot;
        let (pts, count) = piece_ground_points(p.shape, at, rot);
        for &pt in pts.iter().take(count) {
            let closing = (-b.point_velocity(pt).y * h).max(0.0);
            for s in surfaces {
                if pt.x < s.min[0] || pt.x > s.max[0] || pt.z < s.min[1] || pt.z > s.max[1] {
                    continue;
                }
                let dist = pt.y - s.top;
                if dist > margin + closing {
                    continue;
                }
                let mu = det::sqrt(p.friction * s.friction);
                let impulse = warm_lookup(old, usize::MAX, bi, pt, DVec3::Y, t1, t2);
                out.push(PairContact {
                    body_a: usize::MAX,
                    body_b: bi,
                    point_a: DVec3::new(pt.x, s.top, pt.z),
                    point_b: pt,
                    normal: DVec3::Y,
                    t1,
                    t2,
                    dist,
                    friction: mu,
                    impulse,
                });
            }
        }
    }
}

fn piece_ground_points(shape: Shape, at: DVec3, rot: kn_math::DQuat) -> ([DVec3; 8], usize) {
    let mut pts = [DVec3::ZERO; 8];
    match shape {
        Shape::Box { half_extents: e } => {
            for (i, slot) in pts.iter_mut().enumerate() {
                let s = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                *slot = at + rot * DVec3::new(s(1) * e.x, s(2) * e.y, s(4) * e.z);
            }
            (pts, 8)
        }
        Shape::RoundBox { radius, .. } => {
            let e = shape.core();
            for (i, slot) in pts.iter_mut().enumerate() {
                let s = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                *slot = at + rot * DVec3::new(s(1) * e.x, s(2) * e.y, s(4) * e.z) - DVec3::Y * radius.value();
            }
            (pts, 8)
        }
        Shape::Sphere { radius } => {
            let [p0, ..] = &mut pts;
            *p0 = at - DVec3::Y * radius.value();
            (pts, 1)
        }
        Shape::Capsule { half_length, radius } => {
            let ax = rot * DVec3::X;
            let [p0, p1, ..] = &mut pts;
            *p0 = at - ax * half_length.value() - DVec3::Y * radius.value();
            *p1 = at + ax * half_length.value() - DVec3::Y * radius.value();
            (pts, 2)
        }
        Shape::Cylinder { half_length, radius } => {
            let ax = rot * DVec3::X;
            let down = -DVec3::Y + ax * ax.y;
            if down.length() > 1e-3 {
                let d = down.normalize() * radius.value();
                let [p0, p1, ..] = &mut pts;
                *p0 = at - ax * half_length.value() + d;
                *p1 = at + ax * half_length.value() + d;
                (pts, 2)
            } else {
                let u = ax.any_orthonormal_vector();
                let v = ax.cross(u);
                let mut n = 0_usize;
                for s in [-1.0, 1.0] {
                    let c = at + ax * (s * half_length.value());
                    for d in [u, v, -u, -v] {
                        if let Some(slot) = pts.get_mut(n) {
                            *slot = c + d * radius.value();
                            n += 1;
                        }
                    }
                }
                (pts, n)
            }
        }
    }
}
