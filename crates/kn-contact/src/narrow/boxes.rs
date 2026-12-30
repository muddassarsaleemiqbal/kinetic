//! Two sharp boxes: the way that parts them and the points they meet by, found at once.
//!
//! The direction is, of the fifteen that can part two boxes, the one along which they are farthest apart or least in one another (Gottschalk, Lin and Manocha,
//! SIGGRAPH 1996). Along a face's normal, the face of the other box that looks most against it is cut to that face's outline (Sutherland and Hodgman,
//! *Communications of the ACM* 17(1), 1974); across two edges, they meet where those are nearest. A face is taken over an edge that parts them hardly better: the patch of a
//! face holds a box steady, and one point does not.
//!
//! The general search gives the same and was then read again and again to put right what it leaves open for any shape (`narrow.rs`, `Whole::met`). What that settles
//! by more than the direction is left to it here ([`meet`] gives `None`): two edges along one another, and a corner past a corner.

use kn_body::Pose;
use kn_math::{DMat3, DVec3};

use super::laid::{Corner, ROUNDED, edges as along};
use kn_geom::Shape;

/// How much better an edge has to part them than a face, by the boxes' size.
const FACE_FIRST: f64 = 1e-3;
/// How much better a face of b has to than one of a: no more than a rounding.
const A_FIRST: f64 = 1e-6;
/// An edge of each this near to alike, by the square of the sine between them, tells no direction that the faces do not.
const ALIKE: f64 = 1e-6;
/// How near two of the patch's corners are one, by the boxes' size.
const SAME: f64 = 1e-6;
/// The most corners four cuts leave of a quadrilateral.
const MOST: usize = 8;

/// Where two boxes meet: the normal, a's axes, from a to b, and the points.
pub(super) struct Meeting {
    pub normal: DVec3,
    count: usize,
    points: [Corner; MOST],
}

impl Meeting {
    /// How far apart its nearest point is, m.
    pub(super) fn nearest(&self) -> f64 {
        self.points().fold(f64::INFINITY, |d, p| kn_math::det::min(d, p.dist))
    }

    /// Whether what is nearest is no more than an edge's two ends, to within `width`: whether that is one edge along another is for [`super::laid::edges`] to say.
    fn on_an_edge(&self, width: f64) -> bool {
        let near = self.nearest() + width;
        self.points().filter(|p| p.dist <= near).count() <= 3
    }

    /// The points.
    pub(super) fn points(&self) -> impl Iterator<Item = &Corner> + Clone {
        self.points.iter().take(self.count)
    }
}

/// A corner of the outline as it is cut: its place in the face's own two directions and out of it, and what made it.
#[derive(Clone, Copy, Default)]
struct Cut {
    at: [f64; 3],
    made: (u32, u32),
    /// The edge that leaves it.
    leaves: u32,
}

/// The outline: as many corners as `count`.
#[derive(Clone, Copy, Default)]
struct Outline {
    count: usize,
    cuts: [Cut; MOST + 1],
}

impl Outline {
    fn push(&mut self, c: Cut) {
        if let Some(slot) = self.cuts.get_mut(self.count) {
            *slot = c;
            self.count += 1;
        }
    }

    fn cuts(&self) -> impl Iterator<Item = &Cut> + Clone {
        self.cuts.iter().take(self.count)
    }

    /// What of it lies within `half` along direction `k` on the side of `sign`, by an edge named `edge`.
    fn cut(&self, k: usize, sign: f64, half: f64, edge: u32) -> Self {
        let mut kept = Self::default();
        let inside = |c: &Cut| half - sign * c.at.get(k).copied().unwrap_or(0.0);
        for (c, next) in self.cuts().zip(self.cuts().skip(1).chain(self.cuts().take(1))) {
            let (here, there) = (inside(c), inside(next));
            // On the edge is within it, to a billionth of its length: two equal boxes square on one another have every corner there.
            let on = -1e-9 * half;
            let (stays, comes) = (here >= on, there >= on);
            if stays {
                kept.push(*c);
            }
            if stays != comes {
                let share = (here / (here - there)).clamp(0.0, 1.0);
                let mut at = c.at;
                for (x, y) in at.iter_mut().zip(next.at) {
                    *x += (y - *x) * share;
                }
                kept.push(Cut { at, made: (edge, c.leaves), leaves: if stays { edge } else { c.leaves } });
            }
        }
        kept
    }
}

/// The direction that parts two boxes, and by how much.
enum Way {
    /// The normal of face `k` of a or of b.
    FaceOfA(usize),
    FaceOfB(usize),
    /// Across edge `i` of a and `j` of b.
    Edges(DVec3),
}

/// `v`'s component `k`.
fn of(v: DVec3, k: usize) -> f64 {
    match k {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// The unit vector along `k`.
const fn axis(k: usize) -> DVec3 {
    match k {
        0 => DVec3::X,
        1 => DVec3::Y,
        _ => DVec3::Z,
    }
}

/// The way that parts boxes of half extents `a` and `b`, b's axes the columns of `turn` and its middle at `t` in a's, and how far they are apart along it.
fn way(a: DVec3, b: DVec3, turn: &DMat3, t: DVec3) -> (Way, f64) {
    let least = kn_math::det::min(a.min_element(), b.min_element());
    let cols = [turn.x_axis, turn.y_axis, turn.z_axis];
    let mut best = (Way::FaceOfA(0), f64::NEG_INFINITY);
    let reach_b = cols[0].abs() * b.x + cols[1].abs() * b.y + cols[2].abs() * b.z;
    for k in 0..3 {
        let gap = of(t, k).abs() - of(a, k) - of(reach_b, k);
        if gap > best.1 {
            best = (Way::FaceOfA(k), gap);
        }
    }
    for (k, n) in cols.iter().enumerate() {
        let gap = t.dot(*n).abs() - of(b, k) - a.dot(n.abs());
        if gap > best.1 + A_FIRST * least {
            best = (Way::FaceOfB(k), gap);
        }
    }
    let mut across = (DVec3::ZERO, f64::NEG_INFINITY);
    for i in 0..3 {
        for v in cols {
            let n = axis(i).cross(v);
            let long2 = n.length_squared();
            if long2 < ALIKE {
                continue;
            }
            let n = n / kn_math::det::sqrt(long2);
            let gap = t.dot(n).abs()
                - a.dot(n.abs())
                - (cols[0].dot(n) * b.x).abs()
                - (cols[1].dot(n) * b.y).abs()
                - (cols[2].dot(n) * b.z).abs();
            if gap > across.1 {
                across = (n, gap);
            }
        }
    }
    if across.1 > best.1 + FACE_FIRST * least { (Way::Edges(across.0), across.1) } else { best }
}

/// Where a box of half extents `a` and one of `b`, `relative` to it, meet, by every point no farther apart than `reach`; `None` where the general search has to say.
pub(super) fn meet(shapes: (&Shape, &Shape), relative: Pose, reach: f64) -> Option<Meeting> {
    let m = found((shapes.0.local_half_extents(), shapes.1.local_half_extents()), relative, reach)?;
    let size =
        kn_math::det::max(shapes.0.local_half_extents().max_element(), shapes.1.local_half_extents().max_element());
    let along = m.count > 1 && m.on_an_edge(ROUNDED * size) && {
        let places = m.points().map(|p| (p.at.0, p.at.1, p.dist));
        along(shapes, relative, places).is_some()
    };
    (!along).then_some(m)
}

/// [`meet`], whatever lies along what.
fn found((a, b): (DVec3, DVec3), relative: Pose, reach: f64) -> Option<Meeting> {
    let turn = DMat3::from_quat(relative.rotation);
    let t = relative.position;
    let (way, gap) = way(a, b, &turn, t);
    if gap > reach {
        return Some(Meeting { normal: DVec3::ZERO, count: 0, points: [Corner::NONE; MOST] });
    }
    match way {
        Way::FaceOfA(k) => face((a, b), &turn, t, k, reach, false),
        Way::FaceOfB(k) => {
            let back = turn.transpose();
            face((b, a), &back, -(back * t), k, reach, true).map(|mut m| {
                m.normal = -(turn * m.normal);
                m
            })
        }
        Way::Edges(n) => edges((a, b), &turn, t, n * if t.dot(n) < 0.0 { -1.0 } else { 1.0 }, gap),
    }
}

/// Box `b`, its axes the columns of `turn` and its middle at `t`, against face `k` of box `a`: the points, a's axes, as from `a` to `b`, or with the sides told the other way
/// round if `swapped`.
fn face((a, b): (DVec3, DVec3), turn: &DMat3, t: DVec3, k: usize, reach: f64, swapped: bool) -> Option<Meeting> {
    let sign = |x: f64| if x < 0.0 { -1.0 } else { 1.0 };
    let side = sign(of(t, k));
    let n = axis(k) * side;
    let (u, v) = ((k + 1) % 3, (k + 2) % 3);
    // b's face that looks most against `n`.
    let against = turn.transpose() * n;
    let size = against.abs();
    let f = if size.x >= size.y && size.x >= size.z { 0 } else { usize::from(size.y < size.z) + 1 };
    let looks = -sign(of(against, f));
    let (p, q) = ((f + 1) % 3, (f + 2) % 3);
    let code = |k: usize, side: f64| u32::try_from(2 * k + usize::from(side < 0.0) + 1).unwrap_or(0) << 8;
    let (code_a, code_b) = (code(k, side), code(f, looks));
    let mut outline = Outline::default();
    for (i, (x, y)) in (1_u32..).zip([(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]) {
        let corner = axis(f) * (looks * of(b, f)) + axis(p) * (x * of(b, p)) + axis(q) * (y * of(b, q));
        let at = t + *turn * corner;
        let out = at.dot(n) - of(a, k);
        outline.push(Cut { at: [of(at, u), of(at, v), out], made: (0, code_b | i), leaves: code_b | (8 + i) });
    }
    for (i, (d, s)) in (1_u32..).zip([(0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0)]) {
        outline = outline.cut(d, s, if d == 0 { of(a, u) } else { of(a, v) }, code_a | i);
    }
    let (mut m, same) = (Meeting { normal: n, count: 0, points: [Corner::NONE; MOST] }, SAME * a.max_element());
    let back = turn.transpose();
    for c in outline.cuts() {
        let [x, y, dist] = c.at;
        if dist > reach {
            continue;
        }
        let on_a = axis(u) * x + axis(v) * y + n * of(a, k);
        let on_b = back * (on_a + n * dist - t);
        let (at, features) = if swapped { ((on_b, on_a), (c.made.1, c.made.0)) } else { ((on_a, on_b), c.made) };
        let twice = |q: &Corner| q.at.0.distance_squared(at.0) <= same * same;
        if !m.points().any(twice)
            && let Some(slot) = m.points.get_mut(m.count)
        {
            *slot = Corner { at, dist, features };
            m.count += 1;
        }
    }
    // Across the patch and not round it: the solver takes the points in turn, and the far corner answers the first.
    if m.count == 4 {
        m.points.swap(1, 2);
    }
    (m.count > 0).then_some(m)
}

/// The point by which the edges of the two that lie outermost along `n` cross; `None` where they are nearest at an end of either.
fn edges((a, b): (DVec3, DVec3), turn: &DMat3, t: DVec3, n: DVec3, gap: f64) -> Option<Meeting> {
    let back = turn.transpose();
    let n_b = -(back * n);
    // Of each box the corner farthest along the normal, and the axis nearest square to it: the edge runs along that.
    let edge = |h: DVec3, n: DVec3| {
        let size = n.abs();
        let k = if size.x <= size.y && size.x <= size.z { 0 } else { usize::from(size.y > size.z) + 1 };
        let corner = DVec3::new(h.x.copysign(n.x), h.y.copysign(n.y), h.z.copysign(n.z));
        (k, corner - axis(k) * of(corner, k))
    };
    let ((i, on_a), (j, on_b)) = (edge(a, n), edge(b, n_b));
    let (u, v) = (axis(i), *turn * axis(j));
    let from = t + *turn * on_b - on_a;
    // The nearest points of two lines (Ericson, *Real-Time Collision Detection*, 2005, section 5.1.8).
    let uv = u.dot(v);
    let square = 1.0 - uv * uv;
    if square < ALIKE {
        return None;
    }
    let (du, dv) = (from.dot(u), from.dot(v));
    let (s, r) = ((du - uv * dv) / square, (uv * du - dv) / square);
    if s.abs() > of(a, i) || r.abs() > of(b, j) {
        return None;
    }
    let code = |k: usize, at: DVec3| {
        let side = |x: f64| u32::from(x < 0.0);
        EDGE | u32::try_from(k).unwrap_or(0) << 3 | side(at.x) << 2 | side(at.y) << 1 | side(at.z)
    };
    let corner = Corner { at: (on_a + u * s, on_b + axis(j) * r), dist: gap, features: (code(i, on_a), code(j, on_b)) };
    let mut points = [Corner::NONE; MOST];
    points[0] = corner;
    Some(Meeting { normal: n, count: 1, points })
}

/// The mark of an edge among the features.
const EDGE: u32 = 1 << 12;

#[cfg(test)]
mod tests;
