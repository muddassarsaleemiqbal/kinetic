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

/// How round an edge is taken to be where it lies along another, by the shapes' size: a millimetre on a metre.
pub(super) const ROUNDED: f64 = 1e-3;
/// How far into each other two edges may be, by their rounding, and still press between their faces: a hundredth of the shapes' size.
const SAGS: f64 = 10.0;

/// What two shapes meet by where a face of one lies square to the normal.
pub(super) enum Shared {
    /// The corners of the patch two faces share.
    Face(Vec<Corner>),
    /// The edge by which one leans on the other's face.
    Edge(Edge),
}

/// The length of an edge that two shapes meet by.
pub(super) struct Edge {
    /// Its ends.
    pub ends: [Corner; 2],
    /// A manifold's point no farther apart than this is one of it, m.
    pub near: f64,
}

/// The normal (a's axes, from a to b) between two edges that `b`, `relative` to `a`, touches it by, and the length they share, from the manifold's points
/// (each one's place on a and on b, in their own axes, and distance): `None` where what touches is not an edge of each, or the two cross.
///
/// Sharp, such a pair has no normal: any direction between the faces that meet at either edge parts them, and one of those faces' own was taken,
/// whichever came first. Two cards leaning on one another were then held against sliding along one of them the one way and not the other. Each edge is
/// taken as round instead, by [`ROUNDED`], as any real one is: the normal runs from the middle of the one's rounding to the middle of the other's,
/// and turns into a face's own as the edges slide past one another by that much.
pub(super) fn edges(
    (a, b): (&Shape, &Shape),
    relative: Pose,
    points: impl Iterator<Item = (DVec3, DVec3, f64)> + Clone,
) -> Option<(DVec3, Edge)> {
    let radius = ROUNDED * size(a, b);
    // A pair with no point yet, as most are whose boxes meet, lies along nothing.
    points.clone().next()?;
    let least = points.clone().fold(f64::INFINITY, |least, p| kn_math::det::min(least, p.2));
    let near = points.filter(|p| p.2 <= least + radius);
    let on_a = Faces::met(a, near.clone().map(|p| p.0), radius)?;
    let on_b = Faces::met(b, near.map(|p| p.1), radius)?;
    let of_a = on_a.edges();
    let turned = |rim: Rim| {
        let faces = rim.faces.map(|n| relative.rotation * n);
        Rim { faces, ends: rim.ends.map(|p| relative.transform_point(p)), along: way(faces) }
    };
    let of_b: Vec<Rim> = on_b.edges().into_iter().map(turned).collect();
    // At a corner of each, those two of their edges that run alike.
    let mut found = of_a.iter().flat_map(|a| of_b.iter().map(move |b| (a, b)));
    let (normal, ends) = found.find_map(|(of_a, of_b)| along(of_a, of_b, relative, radius))?;
    Some((normal, Edge { ends, near: least + radius }))
}

/// An edge: the outward normals of the two faces that meet there, its two ends, and its direction ([`way`]).
#[derive(Clone, Copy)]
struct Rim {
    faces: [DVec3; 2],
    ends: [DVec3; 2],
    along: DVec3,
}

/// The direction of the edge where two faces of these outward normals meet; zero where they are parallel.
fn way([one, two]: [DVec3; 2]) -> DVec3 {
    one.cross(two).normalize_or_zero()
}

/// The normal between edge `a` and edge `b`, `relative` to it but given in a's axes, each rounded by `radius`, and the ends of the length they share:
/// `None` where they cross or share none.
fn along(
    &Rim { faces: [a1, a2], ends: ends_a, along }: &Rim,
    &Rim { faces: [b1, b2], ends: ends_b, along: of_b }: &Rim,
    relative: Pose,
    radius: f64,
) -> Option<(DVec3, [Corner; 2])> {
    if along.dot(of_b).abs() < SAME_DIRECTION {
        return None;
    }
    // The length they share, and both edges' places at its ends.
    let span = |[p, q]: [DVec3; 2]| {
        (kn_math::det::min(p.dot(along), q.dot(along)), kn_math::det::max(p.dot(along), q.dot(along)))
    };
    let ((a_low, a_high), (b_low, b_high)) = (span(ends_a), span(ends_b));
    let (low, high) = (kn_math::det::max(a_low, b_low), kn_math::det::min(a_high, b_high));
    if high - low <= radius {
        return None;
    }
    let on = |[p, q]: [DVec3; 2], at: f64| p.lerp(q, (at - p.dot(along)) / (q - p).dot(along));
    let middle = 0.5 * (low + high);
    let apart = on(ends_b, middle) - on(ends_a, middle);
    // From the edge to the middle of its rounding.
    let inward = |n1: DVec3, n2: DVec3| (n1 + n2) * (-radius / (1.0 + n1.dot(n2)));
    let between = (inward(b1, b2) - inward(a1, a2)).reject_from_normalized(along);
    let straight = between.try_normalize()?;
    // How far into each other they are tells nothing of the way out while it is no more than a load's sag. Farther in, farther apart than they are
    // round, or past one another, the search's own way holds.
    let deep = apart.dot(straight);
    let across = (apart - straight * deep).reject_from_normalized(along);
    if deep > radius || deep < -SAGS * radius || across.length() > between.length() {
        return None;
    }
    let mut n = between + across;
    // No further round than the faces beside either edge: what of it leans past one of them, by the direction in the other that is square to it.
    let past = |n1: DVec3, n2: DVec3| (n1 - n2 * n1.dot(n2)).normalize_or_zero();
    let sides = [past(a1, a2), past(a2, a1), -past(b1, b2), -past(b2, b1)];
    for _ in 0..2 {
        for side in sides {
            n -= side * kn_math::det::min(n.dot(side), 0.0);
        }
    }
    if n.length() <= ON_EDGE * radius {
        return None;
    }
    let n = n.normalize();
    // Within 1° of a face, that face's own.
    let face = [a1, a2, -b1, -b2].into_iter().find(|f| f.dot(n) >= SAME_DIRECTION).unwrap_or(n);
    let end = |at: f64, k: u32| Corner {
        at: (on(ends_a, at), relative.inverse().transform_point(on(ends_b, at))),
        dist: (on(ends_b, at) - on(ends_a, at)).dot(face),
        features: (ALONG | k, ALONG | k),
    };
    Some((face, [end(low, 1), end(high, 2)]))
}

/// The mark of a contact's end where two edges lie along one another, among the features.
const ALONG: u32 = 1 << 16;

/// The flat faces of a box or a wedge that some points all lie on, to within a width.
struct Faces {
    faces: [(DVec3, f64); 6],
    corners: [DVec3; 8],
    /// A bit a face.
    on: u8,
    width: f64,
}

impl Faces {
    /// Those that `points` all lie on, to within `width` (the shape's own axes): none where that is fewer than two, whose points lie along no
    /// edge, as those of a face on a face do, and none for other shapes.
    fn met(shape: &Shape, points: impl Iterator<Item = DVec3>, width: f64) -> Option<Self> {
        let (faces, corners) = (faces(shape)?, corners(shape).filter(|_| rounded(shape) == 0.0)?);
        let mut met = Self { faces, corners, on: 0b11_1111, width };
        for p in points {
            met.on &= met.under(p);
        }
        (met.on.count_ones() > 1).then_some(met)
    }

    /// The faces that `p` lies on.
    fn under(&self, p: DVec3) -> u8 {
        let on = |(n, off): &(DVec3, f64)| (n.dot(p) - off).abs() <= self.width;
        self.faces.iter().rev().fold(0, |bits, face| bits << 1 | u8::from(on(face)))
    }

    /// The edges where two of them meet: one, or at a corner three.
    fn edges(&self) -> Vec<Rim> {
        let corners = self.corners.map(|p| (p, self.under(p)));
        let met = || self.faces.iter().enumerate().map(|(k, face)| (1_u8 << k, face.0)).filter(|f| self.on & f.0 != 0);
        let mut out = Vec::with_capacity(3);
        for (one, n) in met() {
            for (two, m) in met().filter(|f| f.0 > one) {
                let along = way([n, m]);
                let mut ends = corners.iter().filter(|c| c.1 & (one | two) == one | two);
                if along != DVec3::ZERO
                    && let (Some(p), Some(q)) = (ends.next(), ends.next())
                {
                    out.push(Rim { faces: [n, m], ends: [p.0, q.0], along });
                }
            }
        }
        out
    }
}

/// A corner that two faces meet by.
#[derive(Clone, Copy, Debug)]
pub(super) struct Corner {
    /// Its place on a, in a's axes, and on b, in b's.
    pub at: (DVec3, DVec3),
    /// How far apart the two are along the normal, m.
    pub dist: f64,
    /// What it is made of: a's edge that cut it (0 for none), and b's corner or edge.
    pub features: (u32, u32),
}

impl Corner {
    /// None yet.
    pub(super) const NONE: Self = Self { at: (DVec3::ZERO, DVec3::ZERO), dist: 0.0, features: (0, 0) };
}

/// A corner of the outline as it is cut: its place in the plane, on b's face in a's axes, what made it, and the edge that leaves it.
#[derive(Clone, Copy)]
struct Cut {
    flat: (f64, f64),
    on_b: DVec3,
    made: (u32, u32),
    leaves: u32,
}

/// The corners of the patch that `a` and `b`, `relative` to it, share where a flat face of the one lies square to `n` (a's axes, from a to b), to within
/// 1°, no farther apart than `reach`: b's face cut by a's edges one after another (Sutherland and Hodgman, *Communications of the ACM* 17(1), 1974), both
/// seen along `n`. Where the other's nearest face lies flat on it too, all of them, three or more, and [`Shared::Face`]; where that leans over it, the two
/// ends of the edge it leans on. `None` where neither has such a face or they share less.
pub(super) fn shared((a, b): (&Shape, &Shape), relative: Pose, n: DVec3, reach: f64) -> Option<Shared> {
    let (code_a, (out_a, off_a), own) = facing(a, n)?;
    let n_b = -(relative.rotation.conjugate() * n);
    let (code_b, (out_b, _), other) = facing(b, n_b)?;
    let lies = [out_a.dot(n), out_b.dot(n_b)].map(|along| along >= SAME_DIRECTION);
    if lies == [false; 2] {
        return None;
    }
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
            met.push(Corner { at: (on_a, relative.inverse().transform_point(c.on_b)), dist, features: c.made });
        }
    }
    if lies == [true; 2] {
        return (met.len() >= 3).then_some(Shared::Face(met));
    }
    let near = met.iter().fold(f64::INFINITY, |least, c| kn_math::det::min(least, c.dist)) + ROUNDED * size;
    let mut ends = met.into_iter().filter(|c| c.dist <= near);
    Some(Shared::Edge(Edge { ends: [ends.next()?, ends.next()?], near }))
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

/// The flat face of a box, rounded or not, or a wedge whose outward normal is nearest to `n` (its own axes): a number for it, the face, and its corners in turn.
fn facing(shape: &Shape, n: DVec3) -> Option<(u32, (DVec3, f64), [DVec3; 4])> {
    let all = corners(shape)?;
    let (k, face) = (1_u32..)
        .zip(faces(shape)?)
        .reduce(|best, next| if next.1.0.dot(n) > best.1.0.dot(n) { next } else { best })?;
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
