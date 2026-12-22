//! A dented box's collision geometry (`damage-wear-impacts.md` §4.3): one face of the box replaced by a net of
//! triangles pushed in from it, each triangle the top of a column that goes straight down to the face behind. A
//! column is convex, so the narrow phase collides the skin as a compound of them, and what stands in a dent touches
//! the dent's own floor; a triangle left out (torn) is a hole right through.
//!
//! The columns' shared sides are inside the box and nothing may touch them. A search on one column alone can still
//! give a side's normal, to a corner sunk a hair past its top beside a seam: the known ghost contact of internal edges
//! (Catto, "Ghost collisions", Box2D documentation, 2020; Bullet's `btInternalEdgeUtility`). [`Skin::outward`] puts such
//! a normal back on the column's top, and lets one through only where the skin really faces that way.

use std::collections::BTreeMap;

use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::shape::SharedShape;

use crate::Shape;

/// The thinnest a column is kept, m: a dent driven this near the back is a hole.
const THIN: f64 = 1e-3;
/// How near a face's own direction a found normal counts as pointing out of it: the cosine of 60°.
const FACING: f64 = 0.5;
/// How near a direction is to a face's own to be the face's: the cosine of 1°, parry's own threshold.
const FLAT: f64 = 0.999_847_695_156_391_2;
/// How far past a triangle's side a point still counts as on it, m: rounding, so two neighbours never both miss one.
const WITHIN: f64 = 1e-6;

/// One triangle of the skin and the column under it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Piece {
    /// Its corners, the body's axes, counter-clockwise seen from outside.
    top: [DVec3; 3],
    /// Their feet on the back face.
    foot: [DVec3; 3],
    /// The triangle's outward normal.
    normal: DVec3,
    /// The outward normal of each side with no column beyond it (the box's edge, a hole's): side `i` from corner `i` to
    /// the next.
    open: [Option<DVec3>; 3],
    /// The least cosine between its normal and that of a neighbour it meets at a ridge: 1 where it meets none.
    ridge: f64,
}

/// A box's dented face and the columns under it, in the body's axes.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Skin {
    pieces: Vec<Piece>,
    /// The way the undented face looks.
    out: DVec3,
}

/// Corner `i` of three, round and round.
fn corner(of: [DVec3; 3], i: usize) -> DVec3 {
    let [a, b, c] = of;
    [a, b, c, a].get(i % 3).copied().unwrap_or(a)
}

impl Skin {
    /// The skin whose vertices stand at `at` (the body's axes) and whose whole triangles are `triangles`, looking along
    /// `out`, over a back face `back` metres along `out` from the body's origin. `None` with nothing left of it, or a
    /// vertex that is not finite.
    #[must_use]
    pub fn over(at: &[DVec3], triangles: &[[usize; 3]], out: DVec3, back: f64) -> Option<Self> {
        let out = out.try_normalize()?;
        if !back.is_finite() || at.iter().any(|p| !p.is_finite()) {
            return None;
        }
        let mut kept: Vec<([usize; 3], Piece)> = Vec::with_capacity(triangles.len());
        for &[i, j, k] in triangles {
            let (&a, &b, &c) = (at.get(i)?, at.get(j)?, at.get(k)?);
            let turned = (b - a).cross(c - a).dot(out);
            let (ids, top) = if turned < 0.0 { ([i, k, j], [a, c, b]) } else { ([i, j, k], [a, b, c]) };
            let [p, q, r] = top;
            let Some(normal) = (q - p).cross(r - p).try_normalize() else { continue };
            if normal.dot(out) <= 0.0 || top.iter().any(|p| p.dot(out) - back < THIN) {
                continue;
            }
            let foot = top.map(|p| p - out * (p.dot(out) - back));
            kept.push((ids, Piece { top, foot, normal, open: [None; 3], ridge: 1.0 }));
        }
        // Each side's columns, by its two vertices in order.
        let mut sides: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        let side = |[a, b, c]: [usize; 3]| [(a, b), (b, c), (c, a)].map(|(p, q)| (p.min(q), p.max(q)));
        for (n, &(ids, _)) in kept.iter().enumerate() {
            for s in side(ids) {
                sides.entry(s).or_default().push(n);
            }
        }
        let all: Vec<Piece> = kept.iter().map(|&(_, p)| p).collect();
        let pieces: Vec<Piece> = kept
            .iter()
            .enumerate()
            .map(|(n, &(ids, mut piece))| {
                for (i, (s, open)) in side(ids).into_iter().zip(&mut piece.open).enumerate() {
                    let beyond = sides.get(&s).into_iter().flatten().filter(|&&m| m != n).filter_map(|&m| all.get(m));
                    let mut any = false;
                    for next in beyond {
                        any = true;
                        // A ridge: the neighbour falls away below this triangle's plane.
                        let falls = next.top.iter().any(|&p| (p - corner(piece.top, 0)).dot(piece.normal) < -1e-9);
                        if falls {
                            piece.ridge = piece.ridge.min(piece.normal.dot(next.normal));
                        }
                    }
                    if !any {
                        let along = corner(piece.top, i + 1) - corner(piece.top, i);
                        *open = along.cross(out).try_normalize();
                    }
                }
                piece
            })
            .collect();
        (!pieces.is_empty()).then_some(Self { pieces, out })
    }

    /// The compound of its columns; `None` if parry cannot make one.
    #[must_use]
    pub fn collider(&self) -> Option<SharedShape> {
        // Corners 0 to 2 the top, 3 to 5 their feet: the top, the foot and three sides of two triangles each.
        let faces = vec![[0, 1, 2], [3, 5, 4], [0, 3, 4], [0, 4, 1], [1, 4, 5], [1, 5, 2], [2, 5, 3], [2, 3, 0]];
        let columns: Option<Vec<_>> = self
            .pieces
            .iter()
            .map(|p| {
                let corners = p.top.iter().chain(&p.foot).copied().collect();
                Some((PPose::IDENTITY, SharedShape::convex_mesh(corners, &faces)?))
            })
            .collect();
        Some(SharedShape::compound(columns?))
    }

    /// Whether every corner lies in `shape`'s box, to a nanometre: a dent goes in.
    #[must_use]
    pub fn fits(&self, shape: &Shape) -> bool {
        let Shape::Box { half_extents: h } = *shape else { return false };
        self.pieces.iter().flat_map(|p| p.top.iter().chain(&p.foot)).all(|p| (p.abs() - h).max_element() <= 1e-9)
    }

    /// How many columns it has.
    #[must_use]
    pub fn len(&self) -> usize {
        self.pieces.len()
    }

    /// Whether it has none: never, as [`Skin::over`] makes it.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.pieces.is_empty()
    }

    /// Its whole outside in triangles, counter-clockwise seen from outside, to draw: the face as it is dented, the face
    /// behind, and the sides at its edge and round its holes.
    #[must_use]
    pub fn surface(&self) -> Vec<[DVec3; 3]> {
        let mut out = Vec::with_capacity(2 * self.pieces.len());
        for p in &self.pieces {
            let [d, e, f] = p.foot;
            out.push(p.top);
            out.push([d, f, e]);
            for (i, _) in p.open.iter().enumerate().filter(|(_, side)| side.is_some()) {
                let (a, b) = (corner(p.top, i), corner(p.top, i + 1));
                let (under_a, under_b) = (corner(p.foot, i), corner(p.foot, i + 1));
                out.push([a, under_a, under_b]);
                out.push([a, under_b, b]);
            }
        }
        out
    }

    /// Which way the skin really pushes where a search found the outward direction `found` on column `k`, and whether that
    /// is the triangle's own normal put in its place. It is `found` where that leaves by the back or an open side, or
    /// stands between the triangle and a neighbour it meets at a ridge; else the column's other sides are inside, and
    /// it is the triangle's.
    #[must_use]
    pub fn outward(&self, k: u32, found: DVec3) -> (DVec3, bool) {
        let Some(p) = self.piece(k) else { return (found, false) };
        let faces = p.open.iter().flatten().copied().chain([-self.out]);
        let by = faces.fold((DVec3::ZERO, FACING), |(n, most), f| {
            let along = found.dot(f);
            if along > most { (f, along) } else { (n, most) }
        });
        if by.1 > FACING {
            // The face's own normal, but for the search's tilt.
            return (if by.1 > FLAT { by.0 } else { found }, false);
        }
        if p.ridge < FLAT && found.dot(p.normal) >= p.ridge { (found, false) } else { (p.normal, true) }
    }

    /// Where the triangle of column `k` lies from `at` along its normal; `None` where that misses the triangle, whose
    /// neighbour there has the contact.
    #[must_use]
    pub fn onto(&self, k: u32, at: DVec3) -> Option<DVec3> {
        let p = self.piece(k)?;
        let on = at + p.normal * (corner(p.top, 0) - at).dot(p.normal);
        let within = |i: usize| {
            let (a, b) = (corner(p.top, i), corner(p.top, i + 1));
            let side = (b - a).cross(self.out).normalize_or_zero();
            (on - a).dot(side) <= WITHIN
        };
        (within(0) && within(1) && within(2)).then_some(on)
    }

    /// Column `k`.
    fn piece(&self, k: u32) -> Option<&Piece> {
        self.pieces.get(usize::try_from(k).ok()?)
    }
}

#[cfg(test)]
mod tests;
