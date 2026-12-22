//! One segment as a cylinder, and its share under a level water surface.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};
use kn_person_body::SegmentBody;

use super::wade::DRAG_COEFFICIENT;

/// The drag coefficient of a blunt cylinder longer than two widths, end on, over its end's area (Hoerner 1965, 3-12).
const END_DRAG: f64 = 0.82;

/// A segment as a cylinder: its axis's ends, its radius and its volume.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piece {
    /// One end of the axis, world.
    pub a: DVec3,
    /// The other end of the axis, world.
    pub b: DVec3,
    /// The cylinder's radius, m.
    pub radius: f64,
    /// The segment's volume, m³.
    pub volume: f64,
}

impl Piece {
    /// The segment `body` with its centre of mass at `position` and its frame turned by `rotation`, of density
    /// `density`.
    #[must_use]
    pub fn of(body: &SegmentBody, position: DVec3, rotation: DQuat, density: f64) -> Self {
        let (half, radius) = match body.shape {
            Shape::Capsule { half_length, radius } | Shape::Cylinder { half_length, radius } => {
                (half_length.value() + radius.value(), radius.value())
            }
            Shape::Box { half_extents } | Shape::RoundBox { half_extents, .. } => {
                (half_extents.x, det::sqrt(4.0 * half_extents.y * half_extents.z / core::f64::consts::PI))
            }
            Shape::Sphere { radius } => (radius.value(), radius.value()),
        };
        let axis = rotation * DVec3::X * half;
        let volume = if density > 0.0 { body.mass.value() / density } else { 0.0 };
        Self { a: position - axis, b: position + axis, radius, volume }
    }

    /// The segment standing, as laid out.
    #[must_use]
    pub fn standing(body: &SegmentBody, density: f64) -> Self {
        Self::of(body, body.centre, body.rotation, density)
    }

    /// How high the cylinder reaches above and below its axis: the radius times the sine of the axis's tilt from
    /// vertical.
    fn reach(&self) -> f64 {
        let d = self.b - self.a;
        let len = d.length();
        if len > 0.0 {
            let up = d.y / len;
            self.radius * det::sqrt(det::max(1.0 - up * up, 0.0))
        } else {
            self.radius
        }
    }

    /// The share of the cylinder's volume below the level `level` (world y), in `[0, 1]`.
    ///
    /// A cross-section at the axis point of height `y` is a disc cut by a chord `t = (level − y) / e` of its
    /// half-height `e` from its centre, so its submerged share is `F(t) = 1 − (acos t − t √(1 − t²)) / π`. Along the
    /// axis `y` is linear, so the volume's share is the mean of `F` between the ends' `t`, through `F`'s antiderivative
    /// `G` (`G(−1) = 0`, `G(t) = t` above 1). An upright cylinder (`e = 0`) is a slab.
    #[must_use]
    pub fn submerged(&self, level: f64) -> f64 {
        let e = self.reach();
        let (lo, hi) = (det::min(self.a.y, self.b.y), det::max(self.a.y, self.b.y));
        if e <= 1e-9 * det::max(self.radius, 1e-9) {
            return if hi > lo { det::clamp((level - lo) / (hi - lo), 0.0, 1.0) } else { step(level - lo) };
        }
        let (ta, tb) = ((level - self.a.y) / e, (level - self.b.y) / e);
        if (ta - tb).abs() < 1e-9 {
            return share(ta);
        }
        det::clamp((antiderivative(ta) - antiderivative(tb)) / (ta - tb), 0.0, 1.0)
    }

    /// Where the buoyancy acts: the middle of the axis's submerged length, or the axis's middle if it is all dry or
    /// all wet. Exact for an upright piece; the axis's own point otherwise.
    #[must_use]
    pub fn centre_below(&self, level: f64) -> DVec3 {
        let (lo, hi) = if self.a.y <= self.b.y { (self.a, self.b) } else { (self.b, self.a) };
        if level <= lo.y || level >= hi.y || hi.y <= lo.y {
            return (self.a + self.b) * 0.5;
        }
        let s = (level - lo.y) / (hi.y - lo.y);
        lo + (hi - lo) * (0.5 * s)
    }

    /// The water's drag on the part below `level` for the water passing it at `flow`, of density `density`: the flow
    /// square to the axis pushes on the wet length's side, the flow along it on the end ([`END_DRAG`]), each by its
    /// own square (the cross-flow principle, Hoerner 1965, §637).
    #[must_use]
    pub fn drag(&self, level: f64, flow: DVec3, density: f64) -> DVec3 {
        let axis = (self.b - self.a).normalize_or(DVec3::Y);
        let along = axis * flow.dot(axis);
        let square = flow - along;
        let side = DRAG_COEFFICIENT * 2.0 * self.radius * (self.b - self.a).length();
        let end = END_DRAG * core::f64::consts::PI * self.radius * self.radius;
        (square * (side * square.length()) + along * (end * along.length())) * (0.5 * density * self.submerged(level))
    }

    /// The cylinder's area seen across a horizontal flow, below `level`: its width times its submerged height
    /// along the axis, plus its length across the flow where it lies flat.
    #[must_use]
    pub fn frontal_area(&self, level: f64) -> f64 {
        let d = self.b - self.a;
        let across = det::max(det::hypot(d.x, d.z), 2.0 * self.radius);
        let (lo, hi) = (det::min(self.a.y, self.b.y) - self.reach(), det::max(self.a.y, self.b.y) + self.reach());
        let wet = det::clamp(level, lo, hi) - lo;
        across * wet
    }
}

/// 1 at or above 0, else 0.
fn step(x: f64) -> f64 {
    if x >= 0.0 { 1.0 } else { 0.0 }
}

/// A disc's share below a chord `t` of its radius from its centre.
fn share(t: f64) -> f64 {
    let t = det::clamp(t, -1.0, 1.0);
    1.0 - (det::acos(t) - t * det::sqrt(1.0 - t * t)) / core::f64::consts::PI
}

/// `∫ share`, zero at −1 and `t` above 1.
fn antiderivative(t: f64) -> f64 {
    if t <= -1.0 {
        return 0.0;
    }
    if t >= 1.0 {
        return t;
    }
    let root = det::sqrt(1.0 - t * t);
    t - (t * det::acos(t) - root) / core::f64::consts::PI - root * root * root / (3.0 * core::f64::consts::PI)
}
