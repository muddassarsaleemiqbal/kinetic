//! One side of a pair: the shape it touches with, whole or one of its body's parts, and what a contact reads of it: its
//! flat faces, its roundness and its centre of curvature, all in the body's axes.

use kn_body::BodyEntry;
use kn_geom::{Part, Shape};
use kn_math::DVec3;

/// The shape a body touches with.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct Side<'a> {
    shape: &'a Shape,
    /// The part of the body it is, where the body is made of several.
    part: Option<&'a Part>,
}

impl<'a> Side<'a> {
    /// The body's own shape.
    pub(super) fn whole(body: &'a BodyEntry) -> Self {
        Self { shape: &body.shape, part: None }
    }

    /// Part `k` of the body, or its own shape where it has no parts.
    pub(super) fn of(body: &'a BodyEntry, k: u32) -> Self {
        let part = body.parts.as_ref().and_then(|p| p.part(k));
        part.map_or(Self::whole(body), |p| Self { shape: &p.shape, part: Some(p) })
    }

    /// A direction of the body's axes in the shape's, and back.
    fn into(&self, n: DVec3) -> DVec3 {
        self.part.map_or(n, |p| p.turn.conjugate() * n)
    }

    fn back(&self, n: DVec3) -> DVec3 {
        self.part.map_or(n, |p| p.turn * n)
    }

    /// The outward normal of the one flat face every point (the body's axes) lies on ([`box_face`]).
    pub(super) fn face(&self, points: impl Iterator<Item = DVec3>) -> Option<DVec3> {
        match self.part {
            Some(p) => box_face(self.shape, points.map(|q| p.into_part(q))).map(|n| self.back(n)),
            None => box_face(self.shape, points),
        }
    }

    /// The outward normal of its flat face nearest `n` ([`flat`]).
    pub(super) fn flat(&self, n: DVec3) -> Option<DVec3> {
        flat(self.shape, self.into(n)).map(|f| self.back(f))
    }

    /// Its radius of curvature along `n` ([`curvature`]).
    pub(super) fn curvature(&self, n: DVec3) -> f64 {
        curvature(self.shape, self.into(n))
    }

    /// The centre of curvature at `local` ([`centre`]).
    pub(super) fn centre(&self, local: DVec3, inward: DVec3, round: f64) -> DVec3 {
        match self.part {
            Some(p) => p.at + self.back(centre(self.shape, p.into_part(local), self.into(inward), round)),
            None => centre(self.shape, local, inward, round),
        }
    }
}

/// The outward normal of the one face of a box (`shape`) that every point (its own axes) lies on, if there is one: a
/// box's surface point lies on a face where its coordinate along that axis is the half extent, to the rounding of the
/// box's size, so a point inside a face lies on one, on an edge two, at a corner three. The face is the one their
/// sets share, where exactly one is: a wheel's line across a kerb's edge, its end on the top and the side, is on the
/// top; two planks crossed, every corner of their square on an edge of each, are on the lower's top (the round 18
/// review, finding 3: taken only where every point lay inside one face, an edge point sent the normal back to parry's
/// search direction, degenerate at zero distance, #59). A lone point on an edge or a corner decides nothing.
///
/// A wedge's six faces are read the same way: a voussoir laid against the next at no distance has the same degenerate
/// search.
pub(super) fn box_face(shape: &Shape, points: impl Iterator<Item = DVec3>) -> Option<DVec3> {
    let faces = faces(shape)?;
    let tol = 1e-9 * shape.local_half_extents().max_element();
    // The faces every point so far lies on.
    let mut common = [true; 6];
    let mut any = false;
    for p in points {
        any = true;
        for (all, (n, off)) in common.iter_mut().zip(faces) {
            *all &= (n.dot(p) - off).abs() <= tol;
        }
    }
    let mut shared = common.iter().zip(faces).filter(|(on, _)| **on).map(|(_, (n, _))| n);
    match (any, shared.next(), shared.next()) {
        (true, Some(n), None) => Some(n),
        _ => None,
    }
}

/// The six flat faces of a box, rounded or not, or a wedge, in its own axes: each one's outward normal and how far along it the face
/// stands.
pub(super) fn faces(shape: &Shape) -> Option<[(DVec3, f64); 6]> {
    match *shape {
        Shape::Box { half_extents: h } | Shape::RoundBox { half_extents: h, .. } => Some([
            (DVec3::X, h.x),
            (-DVec3::X, h.x),
            (DVec3::Y, h.y),
            (-DVec3::Y, h.y),
            (DVec3::Z, h.z),
            (-DVec3::Z, h.z),
        ]),
        // Its sides lean in by the taper over its height. Its origin is its centre of mass, `rise` over the middle of
        // that.
        Shape::Wedge { half_extents: h, taper } if h.y > 0.0 => {
            let rise = shape.centroid_rise();
            let side = DVec3::new(2.0 * h.y, taper.value(), 0.0).normalize();
            let out = side.dot(DVec3::new(h.x, -h.y - rise, 0.0));
            Some([
                (side, out),
                (DVec3::new(-side.x, side.y, 0.0), out),
                (DVec3::Y, h.y - rise),
                (-DVec3::Y, h.y + rise),
                (DVec3::Z, h.z),
                (-DVec3::Z, h.z),
            ])
        }
        _ => None,
    }
}

/// The eight corners of a box or a wedge, in its own axes; of a rounded box, those of the box within it that its radius goes round
/// ([`rounded`]).
pub(super) fn corners(shape: &Shape) -> Option<[DVec3; 8]> {
    let (h, taper, rise) = match *shape {
        Shape::RoundBox { .. } => (shape.core(), 0.0, 0.0),
        Shape::Box { half_extents } => (half_extents, 0.0, 0.0),
        Shape::Wedge { half_extents, taper } => (half_extents, taper.value(), shape.centroid_rise()),
        _ => return None,
    };
    let (low, high, narrow) = (-h.y - rise, h.y - rise, h.x - taper);
    Some([
        DVec3::new(-h.x, low, -h.z),
        DVec3::new(-h.x, low, h.z),
        DVec3::new(h.x, low, -h.z),
        DVec3::new(h.x, low, h.z),
        DVec3::new(-narrow, high, -h.z),
        DVec3::new(-narrow, high, h.z),
        DVec3::new(narrow, high, -h.z),
        DVec3::new(narrow, high, h.z),
    ])
}

/// How far a shape's surface stands out from the box that [`corners`] gives, m.
pub(super) fn rounded(shape: &Shape) -> f64 {
    if let Shape::RoundBox { radius, .. } = *shape { radius.value() } else { 0.0 }
}

/// The outward normal of `shape`'s flat face nearest the outward direction `n` (its own axes), if it has one there: a
/// box's face along its nearest axis, a wedge's likewise, a cylinder's end along its axis (x) when `n` is within about 8° of it (past that a
/// cylinder's point is on its side or its rim).
pub(super) fn flat(shape: &Shape, n: DVec3) -> Option<DVec3> {
    let sign = |v: f64| if v < 0.0 { -1.0 } else { 1.0 };
    match *shape {
        Shape::Box { .. } => {
            let a = n.abs();
            Some(if a.x >= a.y && a.x >= a.z {
                DVec3::X * sign(n.x)
            } else if a.y >= a.z {
                DVec3::Y * sign(n.y)
            } else {
                DVec3::Z * sign(n.z)
            })
        }
        Shape::RoundBox { .. } => {
            let a = n.abs();
            let along = if a.x >= a.y && a.x >= a.z {
                DVec3::X * sign(n.x)
            } else if a.y >= a.z {
                DVec3::Y * sign(n.y)
            } else {
                DVec3::Z * sign(n.z)
            };
            (along.dot(n) > ON_FACE).then_some(along)
        }
        Shape::Wedge { .. } => {
            faces(shape)?.into_iter().map(|(f, _)| f).reduce(|best, f| if f.dot(n) > best.dot(n) { f } else { best })
        }
        Shape::Cylinder { .. } if n.x.abs() > 0.99 => Some(DVec3::X * sign(n.x)),
        _ => None,
    }
}

/// A round box touches with a face while its outward normal is within 1° of the face's; past that with its rounded edge or
/// corner. The face's plane is then off by under 2e-4 of the radius.
const ON_FACE: f64 = 0.999_847_695_156_391_2;

/// A cylinder's contact is round while its outward normal's part square to its axis (`√(1 − n_x²)`, the cosine of
/// the camber) is above this: up to 60° of camber. Past it the cylinder lies nearly on its end, on its rim's edge or
/// its face, and the contact is taken as flat.
const ROUND_PART: f64 = 0.5;

/// The distance along the contact normal `n` (the shape's own axes, outward) from `shape`'s centre of curvature there
/// to the point: a sphere's or capsule's radius anywhere (a capsule is a swept sphere); for a cylinder on its side or
/// its rim, where the normal through the point meets the axis: `R / √(1 − n_x²)`, `R` on its side and more on its rim
/// as camber tilts the normal along the axis (the apex of the cone the rim's normals sweep). That centre is on the axis,
/// so a spin about it never moves it, and the point is exactly the centre plus this along the normal, as each solver
/// builds it. Zero on a flat face, an edge or a corner. A wheel cambered past a milliradian was once read as touching
/// on an edge, flat, its friction anchored to the rim's material point, which turns away from the contact as it
/// rolls: on a 2 % crowned road a rolling axle went 10 cm beyond its speed's integral in 1 s and split its steps (the
/// round 12 review, finding 1).
fn curvature(shape: &Shape, n: DVec3) -> f64 {
    let square = kn_math::det::sqrt(kn_math::det::max(1.0 - n.x * n.x, 0.0));
    match *shape {
        Shape::Sphere { radius } | Shape::Capsule { radius, .. } => radius.value(),
        Shape::Cylinder { radius, .. } if square > ROUND_PART => radius.value() / square,
        // Flat on a face; past it, round an edge or a corner, about the inner box's.
        Shape::RoundBox { radius, .. } if n.abs().max_element() <= ON_FACE => radius.value(),
        // A wedge is flat everywhere, like a box: its faces, edges and corners have no curvature.
        Shape::Box { .. } | Shape::RoundBox { .. } | Shape::Cylinder { .. } | Shape::Wedge { .. } => 0.0,
    }
}

/// A contact point's centre of curvature on `shape` (its own axes), the point being `local` and `inward` the normal
/// into the shape there: a sphere's centre, the point of a capsule's segment level with the point, or the point of a
/// cylinder's axis its normal meets ([`curvature`]), exactly, so a round side's contact is built from its centre (spike W, `wheelspin-RESULTS.md`). Taken as
/// the point less its radius along the normal, it carried the narrow phase's own error (parry's EPA, some 6 µm on a
/// 50 mm rotor): off its axis, it orbited the axis as the body turned. The point itself where the radius is zero.
fn centre(shape: &Shape, local: DVec3, inward: DVec3, round: f64) -> DVec3 {
    if round <= 0.0 {
        return local;
    }
    match *shape {
        Shape::Sphere { .. } => DVec3::ZERO,
        Shape::Capsule { half_length, .. } => {
            DVec3::new(local.x.clamp(-half_length.value(), half_length.value()), 0.0, 0.0)
        }
        // Where the normal through the point meets the axis: level with it on the side, beyond the rim under camber.
        Shape::Cylinder { .. } => DVec3::new(local.x + inward.x * round, 0.0, 0.0),
        Shape::Box { .. } | Shape::RoundBox { .. } | Shape::Wedge { .. } => local + inward * round,
    }
}
