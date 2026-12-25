//! One segment as a cylinder, and its share under a level water surface.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};
use kn_person_body::{Joint, SegmentBody};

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
    /// A box's two sides square to its axis: the way each faces (unit vector, world) and its breadth, m; none for a round
    /// segment.
    pub faces: Option<[(DVec3, f64); 2]>,
    /// The share of its two ends open to the water, `a` then `b`: 1 but where its neighbour stands before it.
    pub open: [f64; 2],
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
            // A person has no wedge in them; read as the round body of the same bounds if one ever appears.
            Shape::Wedge { half_extents, .. } => {
                (half_extents.x, det::sqrt(4.0 * half_extents.y * half_extents.z / core::f64::consts::PI))
            }
        };
        let axis = rotation * DVec3::X * half;
        let volume = if density > 0.0 { body.mass.value() / density } else { 0.0 };
        let faces = match body.shape {
            Shape::Box { half_extents: h } | Shape::RoundBox { half_extents: h, .. } => {
                Some([(rotation * DVec3::Y, 2.0 * h.z), (rotation * DVec3::Z, 2.0 * h.y)])
            }
            _ => None,
        };
        Self { a: position - axis, b: position + axis, radius, volume, faces, open: [1.0; 2] }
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
    /// square to the axis pushes on the wet length's side, the flow along it on the end ([`END_DRAG`]) as far as it is open,
    /// each by its own square (the cross-flow principle, Hoerner 1965, §637). Each flat side of a box takes the part of the
    /// flow that meets it (§960).
    #[must_use]
    pub fn drag(&self, level: f64, flow: DVec3, density: f64) -> DVec3 {
        let axis = (self.b - self.a).normalize_or(DVec3::Y);
        let along = axis * flow.dot(axis);
        let square = flow - along;
        let length = (self.b - self.a).length();
        let push = match self.faces {
            None => square * (DRAG_COEFFICIENT * 2.0 * self.radius * length * square.length()),
            // A flat side takes the part of the flow that meets it.
            Some(faces) => faces.into_iter().fold(DVec3::ZERO, |sum, (out, broad)| {
                let into = square.dot(out);
                sum + out * (DRAG_COEFFICIENT * broad * length * into * square.length())
            }),
        };
        let end = END_DRAG * self.end_area() * 0.5 * (self.open[0] + self.open[1]);
        (push + along * (end * along.length())) * (0.5 * density * self.submerged(level))
    }

    /// A round piece from `a` to `b`, open at both ends.
    #[must_use]
    pub const fn round(a: DVec3, b: DVec3, radius: f64, volume: f64) -> Self {
        Self { a, b, radius, volume, faces: None, open: [1.0; 2] }
    }

    /// Covers each segment's ends by the segments joined to them ([`Self::cover`]), `pieces` by [`kn_person_body::Segment::index`].
    pub fn join(pieces: &mut [Option<Self>; 15]) {
        for joint in Joint::ALL {
            let (i, j) = (joint.parent().index(), joint.child().index());
            if let (Some(Some(mut parent)), Some(Some(mut child))) = (pieces.get(i).copied(), pieces.get(j).copied()) {
                parent.cover(&mut child);
                for (k, piece) in [(i, parent), (j, child)] {
                    if let Some(slot) = pieces.get_mut(k) {
                        *slot = Some(piece);
                    }
                }
            }
        }
    }

    /// The area of its section, m².
    #[must_use]
    pub fn end_area(&self) -> f64 {
        core::f64::consts::PI * self.radius * self.radius
    }

    /// Covers the end of `self` and the end of `other` that stand nearest each other: as far as the two lie in one line the
    /// water runs on along them, and only what one is broader than the other is open to it.
    pub fn cover(&mut self, other: &mut Self) {
        let ends = |p: &Self| [p.a, p.b];
        let mut best = (f64::INFINITY, 0, 0);
        for (i, p) in ends(self).into_iter().enumerate() {
            for (j, q) in ends(other).into_iter().enumerate() {
                let d = (p - q).length_squared();
                if d < best.0 {
                    best = (d, i, j);
                }
            }
        }
        // Out of the one's end, and from there along the other: none where they lie side by side.
        let [u, v] = [&*self, &*other].map(|p| (p.b - p.a).normalize_or(DVec3::Y));
        let line = det::max(u.dot(v) * if best.1 == best.2 { -1.0 } else { 1.0 }, 0.0);
        let shared = det::min(self.end_area(), other.end_area()) * line * line;
        let (mine, theirs) = (self.end_area(), other.end_area());
        if let Some(o) = self.open.get_mut(best.1) {
            *o = det::max(*o - shared / mine, 0.0);
        }
        if let Some(o) = other.open.get_mut(best.2) {
            *o = det::max(*o - shared / theirs, 0.0);
        }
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
