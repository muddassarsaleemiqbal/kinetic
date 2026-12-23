//! A rim the rope leaves and takes back (#64).
//!
//! Each reading, a rim's wrap comes from its two tangent points' moves (`rope.rs`): when they cross, the rope has
//! lifted off it, wrapping nothing and running past it on a straight line. Once crossed by more than a grazing
//! touch ([`GRAZE`]), the rim leaves the rope's path: the span before it runs on to the next node the rope lies on,
//! its free length the two spans' and whatever arc was left, and the span after it holds no rope. A straight span
//! that comes to pass inside a rim it left, on the side the rope turns round it, takes the rim back, split at its
//! tangent points: the rope wrapped on the arc between them comes out of the span, and the rest is shared between the
//! two new spans by their lengths, so both are stretched alike. The hybrid wire model inserts and removes its contact
//! nodes so (Servin, Lacoursière, Teichmann and Nordfelth, "Hybrid, multiresolution wires with massless
//! frictionless contacts", *IEEE TVCG* 17(7), 2011). Both keep the rope between its ends: the spans' free lengths
//! plus the arcs on the rims it lies on.
//!
//! The rims beside it are not read afresh: where their tangent points move as the span's far end changes, that is
//! rope moving between them and the span, as any move of theirs is (`rope.rs`). A rim's body stays in the rope's
//! islands while it is off the path (`Rope::nodes` holds every rim), so a rim taken back mid-step joins no new one.

use kn_body::Pose;

use super::{Node, Rope, SHORTEST, Segment, Span};
use crate::tangent::{Circle, GRAZE};

/// Whether the rope has lifted off a rim it wrapped `wrap` rad, its tangent points having crossed past each other by
/// `lift` rad since its arc ran out: crossed by more than a grazing touch, with no more than a grazing arc left. Such a
/// rim leaves the rope's path. Shared with `kn-implicit`, which follows its crane ropes' rims by it.
#[must_use]
pub fn lifted(wrap: f64, lift: f64) -> bool {
    lift > GRAZE && wrap <= GRAZE
}

/// Whether straight `span` passes inside `circle`, a rim the rope has left, on the side the rope turns round it,
/// between its ends: the line's distance from the rim's centre (in its plane, towards where the rope would touch) under
/// its radius by more than a grazing touch, and no further to one side of its plane than its radius. Such a rim takes the rope back. Shared with `kn-implicit`.
#[must_use]
pub fn passes_inside(circle: &Circle, span: &Span) -> bool {
    let along = span.b - span.a;
    let along = along - circle.axis * along.dot(circle.axis);
    let length = along.length();
    if length <= 0.0 {
        return false;
    }
    let travel = along / length;
    // Where the rope would touch the rim, travelling along the span in the rope's sense round it.
    let radial = travel.cross(circle.axis * circle.sense);
    let from = span.a - circle.centre;
    let distance = from.dot(radial);
    let foot = -from.dot(travel) / length;
    let within = distance < circle.radius * (1.0 - GRAZE) && distance > -circle.radius && foot > 0.0 && foot < 1.0;
    // And in its groove, not past it to one side: a slack rope swings over a block that lies on its cheek.
    let beside = (from + (span.b - span.a) * foot).dot(circle.axis);
    within && beside.abs() < circle.radius
}

/// A span of free length `free` taken back onto a rim, split at its tangent points into `before` and `after`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shared {
    /// The free length of the span before the rim, m.
    pub first: f64,
    /// The free length of the span after it, m.
    pub second: f64,
    /// The angle the rope wraps the rim, rad: the rope the spans did not take, to the last bit.
    pub wrap: f64,
}

/// How a span of free length `free` is shared when `circle` takes it back, split into `before` (arriving on the rim)
/// and `after` (leaving it): the rope wrapped on the arc between the tangent points comes out of the span, and the rest
/// is shared between the two by their lengths, so both are stretched alike. `None` when there is too little rope to
/// share or the wrap is no touch (more than half a turn): the rim stays off. Shared with `kn-implicit`.
#[must_use]
pub fn share(free: f64, circle: &Circle, before: &Span, after: &Span) -> Option<Shared> {
    let arc = circle.wrap(circle.radial(before.b), circle.radial(after.a));
    let (l1, l2) = (before.length(), after.length());
    let rest = free - circle.radius * arc;
    if l1 + l2 <= 0.0 || rest < 2.0 * SHORTEST || arc > core::f64::consts::PI {
        return None;
    }
    let first = kn_math::det::max(rest * l1 / (l1 + l2), SHORTEST);
    let second = kn_math::det::max(rest - first, SHORTEST);
    // The rope on the rim is what the spans did not take, to the last bit.
    let wrap = if circle.radius > 0.0 { (free - first - second) / circle.radius } else { 0.0 };
    Some(Shared { first, second, wrap })
}

impl<B: Copy> Rope<B> {
    /// Takes off the path every rim the rope has lifted off, then back every rim a span now passes inside.
    pub(super) fn leave_and_return(&mut self, pose: &impl Fn(B) -> Pose) {
        for i in 1..self.nodes.len().saturating_sub(1) {
            let lifted = self.nodes.get(i).is_some_and(|n| n.is_on() && lifted(n.wrap, n.lift));
            if lifted {
                self.leave(i, pose);
            }
        }
        for i in 1..self.nodes.len().saturating_sub(1) {
            if self.nodes.get(i).is_some_and(|n| !n.is_on()) && self.passes_inside(i, pose) {
                self.take_back(i, pose);
            }
        }
    }

    /// Rim `i` leaves the path: the span arriving on it takes the one leaving it and the arc left on it.
    fn leave(&mut self, i: usize, pose: &impl Fn(B) -> Pose) {
        let (Some(p), Some(circle)) = (self.arriving(i), self.rim(i, pose)) else { return };
        let left = self.segments.get(i).copied().unwrap_or_default();
        let arc = self.nodes.get(i).map_or(0.0, |n| circle.radius * kn_math::det::max(n.wrap, 0.0));
        if let Some(n) = self.nodes.get_mut(i) {
            *n = Node { last: [None; 2], slip: 0, ratio: 1.0, wrap: 0.0, turned: None, lift: 0.0, off: true, ..*n };
        }
        if let Some(s) = self.segments.get_mut(i) {
            *s = Segment::default();
        }
        let span = self.span(p, pose);
        if let Some(s) = self.segments.get_mut(p) {
            s.free += left.free + arc;
            // Its warm start: the two spans' tensions, each the other's but for the rim's friction, met halfway.
            if s.lambda_step > 0.0 && left.lambda_step == s.lambda_step {
                s.lambda = 0.5 * (s.lambda + left.lambda);
            }
            s.slide = 0.0;
            s.span = span;
        }
    }

    /// Whether the span past off-path rim `i` passes inside it ([`passes_inside`]).
    fn passes_inside(&self, i: usize, pose: &impl Fn(B) -> Pose) -> bool {
        let (Some(p), Some(circle)) = (self.arriving(i), self.rim(i, pose)) else { return false };
        self.segments.get(p).is_some_and(|s| passes_inside(&circle, &s.span))
    }

    /// Rim `i` comes back onto the path, splitting the span past it at its tangent points.
    fn take_back(&mut self, i: usize, pose: &impl Fn(B) -> Pose) {
        let (Some(p), Some(circle), Some(body)) =
            (self.arriving(i), self.rim(i, pose), self.nodes.get(i).map(|n| n.body))
        else {
            return;
        };
        let Some(whole) = self.segments.get(p).copied() else { return };
        self.set_off(i, false);
        let (before, after) = (self.span(p, pose), self.span(i, pose));
        let Some(Shared { first, second, wrap }) = share(whole.free, &circle, &before, &after) else {
            // Too little rope to share, or a wrap that is no touch: it stays off.
            self.set_off(i, true);
            return;
        };
        let inverse = pose(body).rotation.inverse();
        if let Some(n) = self.nodes.get_mut(i) {
            n.wrap = wrap;
            n.lift = 0.0;
            n.last = [Some(inverse * circle.radial(before.b)), Some(inverse * circle.radial(after.a))];
        }
        if let Some(s) = self.segments.get_mut(p) {
            s.free = first;
            s.span = before;
        }
        if let Some(s) = self.segments.get_mut(i) {
            *s = Segment { free: second, span: after, slide: 0.0, ..whole };
        }
    }

    /// Marks rim `i` off the path or on it.
    fn set_off(&mut self, i: usize, off: bool) {
        if let Some(n) = self.nodes.get_mut(i) {
            n.off = off;
        }
    }
}

#[cfg(test)]
mod tests;
