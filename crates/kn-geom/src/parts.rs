//! Several shapes in one body, each at its own place (`person.md` §2.2, `damage-wear-structure.md` §3): a wheelbarrow's
//! tray and legs, a chassis less the end that broke off, a boot's sole and heel. The narrow phase collides them as a
//! compound of convex parts.
//!
//! Where two parts meet, the faces between them are inside the body and nothing may touch them, but a search on one part
//! alone can still give such a face's normal, to a corner sunk a hair past the seam: the ghost contact of internal
//! edges (Catto, "Ghost collisions", Box2D documentation, 2020). [`Parts::outward`] tells such a face from an open one.

use kn_math::{DMat3, DQuat, DVec3};
use kn_units::CubicMeters;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::shape::SharedShape;

use crate::Shape;
use crate::collider::convex;

/// How far out of a face a point is looked for inside another part, m: a crack between two parts narrower than this is
/// closed to anything that touches.
const CRACK: f64 = 1e-3;
/// How near a point is to a face to be on it, m: rounding.
const ON: f64 = 1e-6;

/// One shape and its place in its body.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Part {
    /// Its shape.
    pub shape: Shape,
    /// Its centre, in the body's axes, m.
    pub at: DVec3,
    /// Its turn from the body's axes.
    pub turn: DQuat,
}

impl Part {
    /// `shape` centred at `at`, along the body's axes.
    #[must_use]
    pub const fn new(shape: Shape, at: DVec3) -> Self {
        Self { shape, at, turn: DQuat::IDENTITY }
    }

    /// The same part turned by `turn` about its centre.
    #[must_use]
    pub const fn turned(self, turn: DQuat) -> Self {
        Self { turn, ..self }
    }

    /// A point of the body's axes in the part's.
    #[must_use]
    pub fn into_part(&self, p: DVec3) -> DVec3 {
        self.turn.conjugate() * (p - self.at)
    }

    /// Half the size of the box along the body's axes round the part.
    #[must_use]
    pub fn half_extents(&self) -> DVec3 {
        let r = DMat3::from_quat(self.turn);
        DMat3::from_cols(r.x_axis.abs(), r.y_axis.abs(), r.z_axis.abs()) * self.shape.local_half_extents()
    }

    /// Whether `p`, in the body's axes, is in the part or on it.
    fn holds(&self, p: DVec3) -> bool {
        let q = self.into_part(p);
        let r = |radius: kn_units::Meters| radius.value() + ON;
        match self.shape {
            Shape::Box { half_extents } => q.abs().cmple(half_extents + DVec3::splat(ON)).all(),
            Shape::RoundBox { radius, .. } => {
                (q.abs() - self.shape.core()).max(DVec3::ZERO).length_squared() <= r(radius) * r(radius)
            }
            Shape::Sphere { radius } => q.length_squared() <= r(radius) * r(radius),
            Shape::Capsule { half_length, radius } => {
                let along = kn_math::det::clamp(q.x, -half_length.value(), half_length.value());
                (q - DVec3::X * along).length_squared() <= r(radius) * r(radius)
            }
            Shape::Cylinder { half_length, radius } => {
                q.x.abs() <= half_length.value() + ON && q.y * q.y + q.z * q.z <= r(radius) * r(radius)
            }
            // The trapezoid narrows along y: at a height its half width is read off the two faces' widths. The
            // point comes in about the centre of mass, so it is put back about the middle of the height first.
            Shape::Wedge { half_extents: h, taper } => {
                let y = q.y + self.shape.centroid_rise();
                let part = if h.y > 0.0 { kn_math::det::clamp((y + h.y) / (2.0 * h.y), 0.0, 1.0) } else { 0.0 };
                let half = h.x - taper.value() * part;
                y.abs() <= h.y + ON && q.z.abs() <= h.z + ON && q.x.abs() <= half + ON
            }
        }
    }
}

/// The parts of one body, in its axes.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Parts {
    list: Vec<Part>,
}

impl Parts {
    /// The parts in `list`; `None` for none, or for one whose place is not finite or whose turn is no rotation.
    #[must_use]
    pub fn new(list: Vec<Part>) -> Option<Self> {
        let sound = |p: &Part| {
            p.at.is_finite()
                && p.turn.is_normalized()
                && p.shape.local_half_extents().is_finite()
                && p.shape.volume().value() > 0.0
        };
        (!list.is_empty() && list.iter().all(sound)).then_some(Self { list })
    }

    /// The parts, in order.
    #[must_use]
    pub fn list(&self) -> &[Part] {
        &self.list
    }

    /// Part `k`.
    #[must_use]
    pub fn part(&self, k: u32) -> Option<&Part> {
        self.list.get(usize::try_from(k).ok()?)
    }

    /// The box centred on the body's origin that holds every part: what anything that reads one shape a body sees.
    #[must_use]
    pub fn around(&self) -> Shape {
        let half = self.list.iter().fold(DVec3::ZERO, |h, p| h.max(p.at.abs() + p.half_extents()));
        Shape::Box { half_extents: half }
    }

    /// The parts' volumes summed: one inside another counts twice.
    #[must_use]
    pub fn volume(&self) -> CubicMeters {
        CubicMeters::new(self.list.iter().map(|p| p.shape.volume().value()).sum())
    }

    /// The same parts seen from a frame at `origin`, turned by `turn`, both in the axes they are given in now.
    #[must_use]
    pub fn seen_from(&self, origin: DVec3, turn: DQuat) -> Self {
        let back = turn.conjugate();
        let list = self.list.iter();
        Self {
            list: list.map(|p| Part { at: back * (p.at - origin), turn: (back * p.turn).normalize(), ..*p }).collect(),
        }
    }

    /// The compound of the parts.
    #[must_use]
    pub fn collider(&self) -> SharedShape {
        SharedShape::compound(
            self.list
                .iter()
                .map(|p| {
                    let (own, shape) = convex(&p.shape);
                    (PPose::from_parts(p.at, p.turn) * own, shape)
                })
                .collect(),
        )
    }

    /// Which way the body really pushes at the point `at` of part `k` (the body's axes), where a search found the outward
    /// direction `found`: `None` where that is into another part, whose own face there has the contact. A box's edge with
    /// one of its two faces against another part is no edge, so the push there is the open face's.
    #[must_use]
    pub fn outward(&self, k: u32, at: DVec3, found: DVec3) -> Option<DVec3> {
        let Some(part) = self.part(k) else { return Some(found) };
        let me = usize::try_from(k).unwrap_or(usize::MAX);
        let shut = |out: DVec3| {
            let beyond = at + out * CRACK;
            self.list.iter().enumerate().any(|(j, p)| j != me && p.holds(beyond))
        };
        if let Shape::Box { half_extents: h } = part.shape {
            let (q, n) = (part.into_part(at), part.turn.conjugate() * found);
            // The faces the point is on that the direction leaves by, and those of them another part stands against.
            let (mut open, mut closed) = (DVec3::ZERO, false);
            for (axis, c, half, along) in
                [(DVec3::X, q.x, h.x, n.x), (DVec3::Y, q.y, h.y, n.y), (DVec3::Z, q.z, h.z, n.z)]
            {
                if along * c <= 0.0 || c.abs() < half - ON || along.abs() < ON {
                    continue;
                }
                if shut(part.turn * axis * c.signum()) {
                    closed = true;
                } else {
                    open += axis * along;
                }
            }
            if closed {
                return open.try_normalize().map(|n| part.turn * n);
            }
        }
        (!shut(found)).then_some(found)
    }
}

#[cfg(test)]
mod tests;
