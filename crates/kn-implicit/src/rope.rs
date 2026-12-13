//! Ropes as straight spans between their nodes, a one-sided row a span, as in `kn-rope`: each span's ends are its
//! tangent points on its rims (or its fast points), found again each tick. A span's row uses its rims' material
//! velocities at those points, so a turning drum or sheave carries rope in and out; after the move, the rope that
//! went past a tangent point (the material point's distance from the new tangent point along the span) is added to
//! or taken from that span's free length.

use kn_math::{DQuat, DVec3};

use crate::body::Body;
use crate::model::{RopePlace, Spool};
use crate::rows::Rows;

/// A rope node, in its body's frame.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Node {
    pub body: usize,
    pub place: RopePlace,
}

/// A span between nodes `i` and `i + 1`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Span {
    pub free: f64,
    /// Its ends this tick, world.
    pub a: DVec3,
    pub b: DVec3,
    /// Its row group.
    pub group: usize,
    /// Whether it pulls this tick.
    pub taut: bool,
    /// Its last impulse (negative while it pulls).
    pub impulse: f64,
}

/// A rope.
#[derive(Clone, Debug)]
pub(crate) struct Rope {
    pub nodes: Vec<Node>,
    pub spans: Vec<Span>,
    /// The rope on its drum (node 0), when it starts on one.
    pub spool: Option<Spool>,
    pub stiffness: f64,
    pub retardation: f64,
}

/// A point of a rim (centre `c`, unit axis `k`, radius `r`) where a straight line to `other` leaves it tangent, the
/// one of the two nearer `prev`; `prev` if `other` is inside the rim.
fn tangent(c: DVec3, k: DVec3, r: f64, other: DVec3, prev: DVec3) -> DVec3 {
    let d = other - c;
    let d = d - k * d.dot(k);
    let l = d.length();
    if l <= r * (1.0 + 1e-9) {
        return prev;
    }
    let u = d / l;
    let v = k.cross(u);
    let ca = r / l;
    let sa = kn_math::det::sqrt((1.0 - ca * ca).max(0.0));
    let p1 = c + (u * ca + v * sa) * r;
    let p2 = c + (u * ca - v * sa) * r;
    if (p1 - prev).length_squared() <= (p2 - prev).length_squared() { p1 } else { p2 }
}

impl Rope {
    /// Where node `i` holds a span whose other end is at `other`, its last end there being `prev`.
    fn end(&self, i: usize, bodies: &[Body], other: DVec3, prev: DVec3) -> DVec3 {
        let Some(n) = self.nodes.get(i) else { return prev };
        let Some(b) = bodies.get(n.body) else { return prev };
        match n.place {
            RopePlace::Point(p) => b.x + b.q * p,
            RopePlace::Rim { centre, axis, radius } => {
                let r = match (i, self.spool) {
                    (0, Some(s)) => s.radius(),
                    _ => radius,
                };
                tangent(b.x + b.q * centre, b.q * axis, r, other, prev)
            }
        }
    }

    /// Finds every span's ends again from the bodies' poses.
    pub(crate) fn locate(&mut self, bodies: &[Body]) {
        for i in 0..self.spans.len() {
            let Some(s) = self.spans.get(i).copied() else { continue };
            let a = self.end(i, bodies, s.b, s.a);
            let b = self.end(i + 1, bodies, a, s.b);
            let a = self.end(i, bodies, b, a);
            if let Some(span) = self.spans.get_mut(i) {
                span.a = a;
                span.b = b;
            }
        }
    }

    /// Fills span `i`'s row.
    pub(crate) fn span_rows(&self, i: usize, bodies: &[Body], h: f64, rows: &mut Rows) {
        let (Some(s), Some(na), Some(nb)) = (self.spans.get(i), self.nodes.get(i), self.nodes.get(i + 1)) else {
            return;
        };
        let d = s.b - s.a;
        let len = d.length();
        let n = if len > 0.0 { d / len } else { DVec3::NEG_Y };
        if let (Some(ba), Some(bb)) = (bodies.get(na.body), bodies.get(nb.body)) {
            rows.add(0, nb.body, n, (s.b - bb.x).cross(n));
            rows.add(0, na.body, -n, -(s.a - ba.x).cross(n));
        }
        let g = len - s.free;
        if s.taut && s.free > 0.0 {
            let eps = s.free / self.stiffness;
            rows.spook(0, g, eps, self.retardation, h, bodies);
        } else {
            rows.off(0);
        }
    }

    /// After the bodies moved by `dt`: the rope each rim carried past its tangent points moves between the spans.
    pub(crate) fn carry(&mut self, before: &[(DVec3, DQuat)], after: &[Body]) {
        let old: Vec<Span> = self.spans.clone();
        self.locate(after);
        for (i, (o, s)) in old.iter().zip(self.spans.iter_mut()).enumerate() {
            let out = (s.b - s.a).normalize_or_zero();
            for (node, then, now, u) in [(i, o.a, s.a, out), (i + 1, o.b, s.b, -out)] {
                let Some(n) = self.nodes.get(node) else { continue };
                if !matches!(n.place, RopePlace::Rim { .. }) {
                    continue;
                }
                let (Some(&(x0, q0)), Some(b1)) = (before.get(n.body), after.get(n.body)) else { continue };
                let local = q0.inverse() * (then - x0);
                let moved = b1.x + b1.q * local;
                let carried = (moved - now).dot(u);
                s.free += carried;
                // Rope paid off the drum leaves its spool; rope wound on joins it.
                if node == 0
                    && let Some(sp) = self.spool.as_mut()
                {
                    sp.length = (sp.length - carried).max(0.0);
                }
            }
            s.free = s.free.max(1e-3);
        }
    }
}
