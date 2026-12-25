//! Two flat-faced shapes face to face: which of their faces parts them where they just touch, and the corners they meet by.
//!
//! parry's distance search ends at any direction at all where two shapes stand exactly at no distance, and [`super::box_face`] reads the
//! face from the points it found. One point, on a corner of both, decides nothing: a voussoir laid against the next was found along the
//! arch's depth, by one corner, and had nothing to hold it by until it had fallen 2 mm and was searched for again. Five of the
//! twenty-one joints of an arch began so, and it fell at a thickness it should have stood at.
//!
//! And where two faces' outlines lie on one another, as in any stack of equal crates, their common corners are on every edge at once, and
//! by the last bit of a rounding parry's clipping took each to be outside the other. One crate in ten, turned any way, stood on
//! three of its four corners or on two, its own middle on the edge of what held it, or on one of them twice over. Here an edge has a
//! width of a billionth of the shapes' size.

use kn_body::Pose;
use kn_geom::Shape;
use kn_math::DVec3;

use super::cross;
use super::refound::SAME_DIRECTION;
use super::side::{corners, faces, rounded};

/// How far two shapes may stand apart, or into each other, along the face that parts them and still be just touching, and how near two corners
/// are one, both by their size.
const TOUCHES: f64 = 1e-6;
/// How far outside an edge a corner still counts as on it, by the shapes' size.
const ON_EDGE: f64 = 1e-9;

/// The size of a pair, m.
fn size(a: &Shape, b: &Shape) -> f64 {
    kn_math::det::max(a.local_half_extents().max_element(), b.local_half_extents().max_element())
}

/// The face's normal (a's axes, from a to b) that parts `a` and `b`, `relative` to it, where they just touch along it and `n`, the one taken
/// for them, is not it: along `n` they overlap by more. `None` where `n` parts them as well, where no face does (two edges crossed), and
/// for shapes that are round but for a box's rounded edges.
pub(super) fn parting((a, b): (&Shape, &Shape), relative: Pose, n: DVec3) -> Option<DVec3> {
    let of_a = corners(a)?;
    let of_b = corners(b)?.map(|c| relative.transform_point(c));
    let round = rounded(a) + rounded(b);
    let apart = |n: DVec3| {
        let far = of_a.iter().fold(f64::NEG_INFINITY, |far, c| kn_math::det::max(far, c.dot(n)));
        of_b.iter().fold(f64::INFINITY, |near, c| kn_math::det::min(near, c.dot(n))) - far - round
    };
    let slack = TOUCHES * size(a, b);
    let taken = apart(n);
    if taken >= -slack {
        return None;
    }
    let of = |shape: &Shape| faces(shape).into_iter().flatten().map(|(n, _)| n);
    of(a)
        .chain(of(b).map(|n| -(relative.rotation * n)))
        .map(|n| (n, apart(n)))
        .reduce(|best, next| if next.1 > best.1 { next } else { best })
        .filter(|&(_, best)| best.abs() <= slack && best > taken + slack)
        .map(|(n, _)| n)
}

/// A corner that two faces meet by.
#[derive(Clone, Copy, Debug)]
pub(super) struct Corner {
    /// Its place on a, in a's axes, and on b, in b's.
    pub at: (DVec3, DVec3),
    /// What it is made of: a's edge that cut it (0 for none), and b's corner or edge.
    pub features: (u32, u32),
}

/// A corner of the outline as it is cut: its place in the plane, on b's face in a's axes, what made it, and the edge that leaves it.
#[derive(Clone, Copy)]
struct Cut {
    flat: (f64, f64),
    on_b: DVec3,
    made: (u32, u32),
    leaves: u32,
}

/// The corners of the patch that `a` and `b`, `relative` to it, share where a flat face of each lies along `n` (a's axes, from a to b), to within
/// 1°, and no farther apart than `reach`: b's face cut by a's edges one after another (Sutherland and Hodgman, *Communications of the ACM* 17(1),
/// 1974). `None` where they are not face to face or share no patch.
pub(super) fn shared((a, b): (&Shape, &Shape), relative: Pose, n: DVec3, reach: f64) -> Option<Vec<Corner>> {
    let (code_a, (out_a, off_a), own) = facing(a, n)?;
    let (code_b, _, other) = facing(b, -(relative.rotation.conjugate() * n))?;
    let size = size(a, b);
    let (u, v) = n.normalize_or(DVec3::Z).any_orthonormal_pair();
    let flat = |p: DVec3| (p.dot(u), p.dot(v));
    let mut patch: Vec<Cut> = Vec::with_capacity(8);
    for (k, c) in (1_u32..).zip(other) {
        let on_b = relative.transform_point(c);
        patch.push(Cut { flat: flat(on_b), on_b, made: (0, code_b | k), leaves: code_b | (8 + k) });
    }
    let ring = own.map(flat);
    let turns = (0..4).map(|i| cross(at(&ring, 0), at(&ring, i), at(&ring, i + 1))).sum::<f64>().signum();
    for (edge, i) in (1_u32..).zip(0..4) {
        let (from, to) = (at(&ring, i), at(&ring, i + 1));
        let long = kn_math::det::hypot(to.0 - from.0, to.1 - from.1);
        let inside = |c: &Cut| turns * cross(from, to, c.flat) / long;
        patch = cut(&patch, inside, ON_EDGE * size, code_a | edge);
    }
    let steep = out_a.dot(n);
    let mut met: Vec<Corner> = Vec::with_capacity(patch.len());
    for c in patch {
        // From b's face back along the normal to a's.
        let dist = (out_a.dot(c.on_b) - off_a) / steep;
        let on_a = c.on_b - n * dist;
        let near = |q: &Corner| q.at.0.distance_squared(on_a) <= (TOUCHES * size) * (TOUCHES * size);
        if dist <= reach && !met.iter().any(near) {
            met.push(Corner { at: (on_a, relative.inverse().transform_point(c.on_b)), features: c.made });
        }
    }
    (met.len() >= 3).then_some(met)
}

/// What of the outline `patch` is on the side of an edge that `inside` gives as positive, m, to within `width`; `edge` names it.
fn cut(patch: &[Cut], inside: impl Fn(&Cut) -> f64, width: f64, edge: u32) -> Vec<Cut> {
    let mut kept = Vec::with_capacity(patch.len() + 1);
    for (c, next) in patch.iter().zip(patch.iter().cycle().skip(1)) {
        let (here, there) = (inside(c), inside(next));
        let (stays, comes) = (here >= -width, there >= -width);
        if stays {
            kept.push(*c);
        }
        if stays != comes {
            let share = (here / (here - there)).clamp(0.0, 1.0);
            let between = |p: f64, q: f64| p + (q - p) * share;
            kept.push(Cut {
                flat: (between(c.flat.0, next.flat.0), between(c.flat.1, next.flat.1)),
                on_b: c.on_b.lerp(next.on_b, share),
                made: (edge, c.leaves),
                // Going out it runs on along this edge, coming in along the one it came by.
                leaves: if stays { edge } else { c.leaves },
            });
        }
    }
    kept
}

/// The flat face of a box, rounded or not, or a wedge whose outward normal is within 1° of `n` (its own axes): a number for it, the face, and its corners in turn.
fn facing(shape: &Shape, n: DVec3) -> Option<(u32, (DVec3, f64), [DVec3; 4])> {
    let all = corners(shape)?;
    let (k, face) = (1_u32..).zip(faces(shape)?).find(|(_, (out, _))| out.dot(n) >= SAME_DIRECTION)?;
    let turn: [usize; 4] = match k {
        1 => [2, 3, 7, 6],
        2 => [0, 1, 5, 4],
        3 => [4, 5, 7, 6],
        4 => [0, 1, 3, 2],
        5 => [1, 3, 7, 5],
        _ => [0, 2, 6, 4],
    };
    // A rounded box's flat ends where its rounding begins, over the corners of the box within.
    let out = face.0 * rounded(shape);
    Some((k << 8, face, turn.map(|i| all.get(i).copied().unwrap_or_default() + out)))
}

/// The `i`th corner of a ring of four, round again past the last.
fn at(ring: &[(f64, f64); 4], i: usize) -> (f64, f64) {
    ring.get(i % 4).copied().unwrap_or_default()
}
