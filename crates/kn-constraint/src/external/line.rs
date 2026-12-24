//! A row along the line between two bodies' points, a spring's or a strut's: which way it acts and how long it is, read
//! anew each substep from where the bodies stand.
//!
//! Kept as the step's start gave it, the way of a spring between two arms that swing past each other was off by the angle
//! they had turned it through since, and its length by half that angle's square: it pushed them on along their way, and
//! gained a few percent of their energy a second (decisions §1223).

use kn_articulation::{ExternalEntry, ExternalSide};
use kn_body::Place;
use kn_math::DVec3;

use super::base;
use crate::Scene;
use crate::view::View;

/// The least length that has a way, m.
const SHORT: f64 = 1e-6;

impl Scene<'_> {
    /// The way from a line row's first point to its second, scaled as its force is and turned to push them apart where
    /// that does, and how far along it the two stand from where they were set.
    fn line(&self, e: &ExternalEntry) -> Option<(DVec3, f64)> {
        let from = e.line?;
        let [
            Some(ExternalSide::Body { body: a, local: x, .. }),
            Some(ExternalSide::Body { body: b, local: y, force, .. }),
            None,
        ] = e.sides
        else {
            return None;
        };
        let way = self.point(b, y) - self.point(a, x);
        let length = way.length();
        let times = if force.dot(way) < 0.0 { -force.length() } else { force.length() };
        // A force that is its mean over the substep acts along the way halfway through it: along the one at its start it
        // pushed two bodies that whirl about each other on, a fifth of a percent of their energy each substep at 0.04
        // rad in one.
        let along = if e.mean { self.halfway(b, y) - self.halfway(a, x) } else { way };
        let fair = length > SHORT && along.length() > SHORT;
        fair.then(|| (along * (times / along.length()), times * (length - from)))
    }

    /// A body's point as the body stands.
    fn point(&self, body: usize, local: DVec3) -> DVec3 {
        crate::pose_of(self.bodies, self.statics, self.trees, body).transform_point(local)
    }

    /// Where a body's point is halfway through the substep, as its free motion takes it.
    fn halfway(&self, body: usize, local: DVec3) -> DVec3 {
        let now = self.point(body, local);
        if let Some(start) = self.start_of(body) {
            return (start.transform_point(local) + now) * 0.5;
        }
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return now };
        let Some(l) = self.trees.get(tree).and_then(|t| t.links.get(link)) else { return now };
        now + (l.v.lin + l.v.ang.cross(now - l.dyn_.at)) * (0.5 * self.substep())
    }

    /// A row's sides as they stand: a line row's along the line now, any other's as set.
    pub(super) fn sides_now(&self, e: &ExternalEntry) -> [Option<ExternalSide>; 3] {
        let Some((way, _)) = self.line(e) else { return e.sides };
        let mut sides = e.sides;
        for (side, along) in sides.iter_mut().zip([-way, way]) {
            if let Some(ExternalSide::Body { force, .. }) = side {
                *force = along;
            }
        }
        sides
    }

    /// Where a line row stands, by how far apart its points are, its sides kept along the line as it lies; `None` for any
    /// other row.
    pub(super) fn line_place(&mut self, ei: usize) -> Option<f64> {
        let e = *self.externals.get(ei)?;
        e.line?;
        for side in e.sides.iter().flatten() {
            if let ExternalSide::Body { body, .. } = *side
                && let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place)
                && let Some(t) = self.trees.get_mut(tree)
            {
                t.fresh_path(self.statics, link);
            }
        }
        let sides = self.sides_now(&e);
        if let Some(e) = self.externals.get_mut(ei) {
            // Kept, so that which way along the line it acts is still known once the line has turned right round.
            e.sides = sides;
        }
        self.line(&e).map(|(_, moved)| base(e.kind) + moved)
    }
}
