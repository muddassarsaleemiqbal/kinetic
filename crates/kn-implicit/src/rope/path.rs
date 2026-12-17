//! A rim the rope leaves and takes back (#104, part 3), by the world's rules (`kn-rope`'s `leave.rs`, decisions §107).
//!
//! Each tick after the move, every interior rim with a sense has its wrap followed from where the rope now arrives on
//! it and leaves it: the arc between the two tangent points in the rope's sense, kept continuous from the last tick's,
//! so it runs on below zero when the tangent points cross. Once the rope has lifted off a rim by more than a grazing
//! touch ([`kn_rope::lifted`]), the rim leaves the path: its two spans become one, their free lengths and the arc's
//! rope (below zero: what the turning rim carried out past the crossing, rope the rim never held) added, the rim kept
//! aside in the design order. A straight span that comes to pass inside a rim it left, on the side the rope turns
//! round it ([`kn_rope::passes_inside`]), takes the rim back, split at its tangent points, its free length shared as
//! the world shares it ([`kn_rope::share`]). Both keep the rope between its ends, the spans' free lengths and the arcs
//! on the rims it lies on, as the world's rope does (Servin, Lacoursière, Teichmann and Nordfelth, "Hybrid,
//! multiresolution wires with massless frictionless contacts", *IEEE TVCG* 17(7), 2011, insert and remove their
//! contact nodes so).
//!
//! Where a span's end on a neighbouring rim moves because its far end changed, that is rope moving between that rim
//! and the span, taken as the tick's move takes it (`Rope::take`). The path's spans are row groups, so the solver lays
//! its rows out again when a path changes (`Solver::lay_out_rows`).

use kn_math::DVec3;
use kn_rope::tangent::{Circle, signed_angle};

use super::{Node, Rope, Span, turns};
use crate::body::Body;
use crate::model::RopePlace;

impl Rope {
    /// Node `n`'s rim as a circle in the world, if it is a rim with a sense (one the rope may leave).
    fn circle(n: &Node, bodies: &[Body]) -> Option<Circle> {
        let RopePlace::Rim { centre, axis, radius, sense, .. } = n.place else { return None };
        let b = bodies.get(n.body)?;
        (sense != 0.0).then(|| Circle { centre: b.x + b.q * centre, axis: b.q * axis, radius, sense })
    }

    /// Each interior rim's wrap as its spans stand, the arc (rad, in `[0, 2π)`) from where the rope arrives on it to
    /// where it leaves: its wrap when the rope is made.
    pub(crate) fn start_wraps(&mut self, bodies: &[Body]) {
        for i in 1..self.nodes.len().saturating_sub(1) {
            let (Some(c), Some(prev), Some(curr)) =
                (self.nodes.get(i).and_then(|n| Self::circle(n, bodies)), self.spans.get(i - 1), self.spans.get(i))
            else {
                continue;
            };
            let wrap = c.wrap(c.radial(prev.b), c.radial(curr.a));
            if let Some(n) = self.nodes.get_mut(i) {
                n.wrap = wrap;
            }
        }
    }

    /// The rope between its ends, unstretched: its path's spans' free lengths and the arcs on its interior rims.
    pub(crate) fn length(&self) -> f64 {
        let spans: f64 = self.spans.iter().map(|s| s.free).sum();
        let arcs: f64 = (1..self.nodes.len().saturating_sub(1))
            .filter_map(|i| {
                let n = self.nodes.get(i)?;
                let RopePlace::Rim { radius, sense, .. } = n.place else { return None };
                Some(radius * if sense != 0.0 { n.wrap } else { self.wrap(i) })
            })
            .sum();
        spans + arcs
    }

    /// After the move: follows each rim's wrap, takes off the path every rim the rope has lifted off, then back every
    /// rim a span now passes inside. Whether the path changed.
    pub(crate) fn follow(&mut self, bodies: &[Body]) -> bool {
        self.follow_wraps(bodies);
        let mut changed = false;
        let mut i = 1;
        while i + 1 < self.nodes.len() {
            let lifted = self.nodes.get(i).is_some_and(|n| {
                Self::circle(n, bodies).is_some() && kn_rope::lifted(n.wrap.max(0.0), (-n.wrap).max(0.0))
            });
            if lifted && self.leave(i, bodies) {
                changed = true;
            } else {
                i += 1;
            }
        }
        let mut k = 0;
        while k < self.off.len() {
            if self.take_back(k, bodies) {
                changed = true;
            } else {
                k += 1;
            }
        }
        changed
    }

    /// Each interior rim's wrap from its tangent points now, the turns between it and its last kept.
    fn follow_wraps(&mut self, bodies: &[Body]) {
        for i in 1..self.nodes.len().saturating_sub(1) {
            let (Some(c), Some(prev), Some(curr)) =
                (self.nodes.get(i).and_then(|n| Self::circle(n, bodies)), self.spans.get(i - 1), self.spans.get(i))
            else {
                continue;
            };
            let now = signed_angle(c.radial(prev.b), c.radial(curr.a), c.axis * c.sense);
            if let Some(n) = self.nodes.get_mut(i) {
                let turns = ((now - n.wrap) / core::f64::consts::TAU).round();
                n.wrap = now - core::f64::consts::TAU * turns;
            }
        }
    }

    /// Path node `i` leaves the path: the span arriving on it takes the one leaving it and the arc's rope. Whether it
    /// left.
    fn leave(&mut self, i: usize, bodies: &[Body]) -> bool {
        let (Some(node), Some(prev), Some(curr)) =
            (self.nodes.get(i).copied(), self.spans.get(i - 1).copied(), self.spans.get(i).copied())
        else {
            return false;
        };
        let RopePlace::Rim { radius, .. } = node.place else { return false };
        self.nodes.remove(i);
        self.spans.remove(i);
        let joined = Span {
            free: prev.free + curr.free + radius * node.wrap,
            a: prev.a,
            b: curr.b,
            group: prev.group,
            taut: prev.taut || curr.taut,
            // Its warm start: the two spans' tensions, each the other's but for the rim's friction, met halfway.
            impulse: 0.5 * (prev.impulse + curr.impulse),
        };
        if let Some(s) = self.spans.get_mut(i - 1) {
            *s = joined;
        }
        self.retangent(i - 1, bodies);
        let at = self.off.partition_point(|n| n.design < node.design);
        self.off.insert(at, Node { slip: 0, ratio: 1.0, t_slack: 0.0, wrap: 0.0, ..node });
        true
    }

    /// Span `k`'s ends found again for its nodes as they now are, the rope its ends' moves round turning rims carry
    /// taken into it (no rim turned: each end's last point is where the rope was).
    fn retangent(&mut self, k: usize, bodies: &[Body]) {
        let Some(s) = self.spans.get(k).copied() else { return };
        let a = self.end(k, bodies, s.b, s.a);
        let b = self.end(k + 1, bodies, a, s.b);
        let a = self.end(k, bodies, b, a);
        if let Some(span) = self.spans.get_mut(k) {
            span.a = a;
            span.b = b;
        }
        let out = (b - a).normalize_or_zero();
        for (node, then, now, u) in [(k, s.a, a, out), (k + 1, s.b, b, -out)] {
            if self.nodes.get(node).is_some_and(turns) {
                self.take(k, node, (then - now).dot(u));
            }
        }
        if let Some(span) = self.spans.get_mut(k) {
            span.free = span.free.max(1e-3);
        }
    }

    /// Off rim `k` back onto the path if the path's span past it passes inside it, split there at its tangent points.
    /// Whether it came back.
    fn take_back(&mut self, k: usize, bodies: &[Body]) -> bool {
        let Some(node) = self.off.get(k).copied() else { return false };
        let Some(c) = Self::circle(&node, bodies) else { return false };
        // The path's span past it: from the last node before it the rope lies on.
        let Some(p) = self.nodes.iter().rposition(|n| n.design < node.design) else { return false };
        let Some(whole) = self.spans.get(p).copied() else { return false };
        if !kn_rope::passes_inside(&c, &kn_rope::Span { a: whole.a, b: whole.b }) {
            return false;
        }
        // The tangent points on the rim and on its neighbours, found from each other in turn.
        let a = self.end(p, bodies, c.tangent(whole.a, false), whole.a);
        let into = c.tangent(a, false);
        let a = self.end(p, bodies, into, a);
        let b = self.end(p + 1, bodies, c.tangent(whole.b, true), whole.b);
        let from = c.tangent(b, true);
        let b = self.end(p + 1, bodies, from, b);
        let (before, after) = (kn_rope::Span { a, b: into }, kn_rope::Span { a: from, b });
        let Some(shared) = kn_rope::share(whole.free, &c, &before, &after) else { return false };
        self.off.remove(k);
        self.nodes.insert(p + 1, Node { wrap: shared.wrap, ..node });
        let span = |free: f64, (a, b): (DVec3, DVec3)| Span { free, a, b, ..whole };
        if let Some(s) = self.spans.get_mut(p) {
            *s = span(shared.first, (a, into));
        }
        self.spans.insert(p + 1, span(shared.second, (from, b)));
        // The neighbours' ends moved round their rims: rope between them and the new spans.
        for (span, node, then, now, u) in
            [(p, p, whole.a, a, before.direction()), (p + 1, p + 2, whole.b, b, -after.direction())]
        {
            if self.nodes.get(node).is_some_and(turns) {
                self.take(span, node, (then - now).dot(u));
            }
            if let Some(s) = self.spans.get_mut(span) {
                s.free = s.free.max(1e-3);
            }
        }
        true
    }
}

#[cfg(test)]
mod tests;
