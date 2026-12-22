//! Ropes as straight spans between their nodes, a one-sided row a span, as in `kn-rope`: each span's ends are its
//! tangent points on its rims (or its fast points), found again each tick. A span's row uses its rims' material
//! velocities at those points, so a turning drum or sheave carries rope in and out; after the move, the rope that
//! went past a tangent point (the material point's distance from the new tangent point along the span) is added to
//! or taken from that span's free length. A rim the rope lifts off leaves its path, and one a span comes to pass
//! inside takes it back, as in the world (`path.rs`).

use kn_math::{DQuat, DVec3};

use crate::body::Body;
use crate::model::{RopePlace, Spool};
use crate::rows::Rows;

/// A rope node, in its body's frame.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Node {
    pub body: usize,
    pub place: RopePlace,
    /// Capstan slip state on a sliding rim: `0` holding, `1` slipping from span `i-1` to `i`, `-1` from `i` to `i-1`.
    pub slip: i8,
    /// Capstan ratio `e^{μ θ}` when slipping.
    pub ratio: f64,
    /// Slack-side tension estimate, N, when slipping.
    pub t_slack: f64,
    /// Its place among the nodes the rope was made over (start, rims, end), which a rim off the path keeps.
    pub design: usize,
    /// On an interior rim with a sense: the angle the rope wraps it, rad, followed through each move of its tangent
    /// points, below zero once they have crossed (`path.rs`).
    pub wrap: f64,
}

/// A span between nodes `i` and `i + 1`.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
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
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Rope {
    /// The nodes the rope lies on, its path: a span between each two.
    pub nodes: Vec<Node>,
    /// The rims it has left, in the order it was made over them (`path.rs`).
    pub off: Vec<Node>,
    pub spans: Vec<Span>,
    /// The rope on its drum (node 0), when it starts on one.
    pub spool: Option<Spool>,
    pub stiffness: f64,
    pub retardation: f64,
    /// Its mass a metre, kg/m.
    pub density: f64,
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
            RopePlace::Rim { centre, axis, radius, .. } => {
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

    /// Hangs each span's weight, its mass a metre times its free length, half at each of its ends on the bodies there
    /// for this tick, as gravity acts on them: the span is its straight chord carrying its tension, its weight shared
    /// by its ends, so their tensions differ by its weight a metre times their difference in height, to first order in
    /// the sag (`kn-rope`, `weight.rs`; Irvine, *Cable Structures*, 1981, chapter 2).
    pub(crate) fn hang_weights(&self, bodies: &mut [Body], g: DVec3) {
        if self.density <= 0.0 {
            return;
        }
        for (i, s) in self.spans.iter().enumerate() {
            let half = g * (0.5 * self.density * s.free);
            for (node, at) in [(i, s.a), (i + 1, s.b)] {
                let Some(b) = self.nodes.get(node).and_then(|n| bodies.get_mut(n.body)) else { continue };
                if b.fixed || b.asleep || b.merged_into.is_some() {
                    continue;
                }
                b.ext_force += half;
                b.ext_torque += (at - b.x).cross(half);
            }
        }
    }

    /// Fills span `i`'s row (or the combined two-span row when interior node `i` is slipping over a capstan bar).
    pub(crate) fn span_rows(&self, i: usize, bodies: &[Body], h: f64, rows: &mut Rows) {
        if self.nodes.get(i + 1).is_some_and(|n| n.slip != 0) {
            rows.off(0);
            return;
        }
        if i > 0 && self.nodes.get(i).is_some_and(|n| n.slip != 0) {
            self.tied_span_rows(i, bodies, h, rows);
            return;
        }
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

    /// Combined length row `G_{i-1} + G_i` for a rope slipping over interior rim `i`.
    fn tied_span_rows(&self, i: usize, bodies: &[Body], h: f64, rows: &mut Rows) {
        let (Some(prev), Some(curr)) = (self.spans.get(i - 1), self.spans.get(i)) else { return };
        let (Some(n0), Some(n1), Some(n2)) = (self.nodes.get(i - 1), self.nodes.get(i), self.nodes.get(i + 1)) else {
            return;
        };
        let d0 = prev.b - prev.a;
        let l0 = d0.length();
        let u0 = if l0 > 0.0 { d0 / l0 } else { DVec3::NEG_Y };
        let d1 = curr.b - curr.a;
        let l1 = d1.length();
        let u1 = if l1 > 0.0 { d1 / l1 } else { DVec3::NEG_Y };
        if let (Some(b0), Some(b1), Some(b2)) = (bodies.get(n0.body), bodies.get(n1.body), bodies.get(n2.body)) {
            rows.add(0, n1.body, u0, (prev.b - b1.x).cross(u0));
            rows.add(0, n0.body, -u0, -(prev.a - b0.x).cross(u0));
            rows.add(0, n2.body, u1, (curr.b - b2.x).cross(u1));
            rows.add(0, n1.body, -u1, -(curr.a - b1.x).cross(u1));
        }
        let free = prev.free + curr.free;
        let g = (l0 + l1) - free;
        if (prev.taut || curr.taut) && free > 0.0 {
            rows.spook(0, g, free / self.stiffness, self.retardation, h, bodies);
        } else {
            rows.off(0);
        }
    }

    /// Capstan friction force contributions `(body, force, torque)` for every currently slipping interior rim.
    pub(crate) fn capstan_forces(&self, bodies: &[Body]) -> Vec<(usize, DVec3, DVec3)> {
        let mut out = Vec::new();
        for i in 1..self.nodes.len().saturating_sub(1) {
            let Some(node) = self.nodes.get(i) else { continue };
            if node.slip == 0 || node.t_slack <= 0.0 {
                continue;
            }
            let (Some(prev), Some(curr)) = (self.spans.get(i - 1), self.spans.get(i)) else { continue };
            let (Some(n0), Some(n2)) = (self.nodes.get(i - 1), self.nodes.get(i + 1)) else { continue };
            let (Some(b0), Some(b1), Some(b2)) = (bodies.get(n0.body), bodies.get(node.body), bodies.get(n2.body))
            else {
                continue;
            };
            let u0 = (prev.b - prev.a).normalize_or_zero();
            let u1 = (curr.b - curr.a).normalize_or_zero();
            // `delta_t = (R - 1)/2 * T_slack`: adds tension to tight span (`-G_tight`) and removes from slack (`+G_slack`).
            let dt = 0.5 * (node.ratio - 1.0) * node.t_slack * f64::from(node.slip);
            // When slip > 0: tight = curr (i), slack = prev (i-1): `+dt * G_{i-1} - dt * G_i`.
            out.push((n0.body, -u0 * dt, -(prev.a - b0.x).cross(u0) * dt));
            out.push((node.body, (u0 + u1) * dt, ((prev.b - b1.x).cross(u0) + (curr.a - b1.x).cross(u1)) * dt));
            out.push((n2.body, -u1 * dt, -(curr.b - b2.x).cross(u1) * dt));
        }
        out
    }

    /// The points of the line it lies on, from its start to its end: each span's ends and, round each interior rim, points
    /// along the arc between them no further than 15° apart, the way the rope runs (as `kn_rope::Rope::curve`).
    pub(crate) fn curve(&self, bodies: &[Body]) -> Vec<DVec3> {
        const STEP: f64 = core::f64::consts::PI / 12.0;
        let mut out = Vec::new();
        let mut last: Option<Span> = None;
        for (node, span) in self.nodes.iter().zip(&self.spans) {
            if let (Some(before), RopePlace::Rim { centre, axis, .. }, Some(b)) =
                (last, node.place, bodies.get(node.body))
            {
                let (centre, axis) = (b.x + b.q * centre, b.q * axis);
                let radial = |p: DVec3| {
                    let d = p - centre;
                    d - axis * d.dot(axis)
                };
                let (from, to) = (radial(before.b), radial(span.a));
                let axis = if axis.cross(from).dot(before.b - before.a) < 0.0 { -axis } else { axis };
                let turn = kn_math::det::atan2(axis.dot(from.cross(to)), from.dot(to));
                // A hair back is a rope that grazes the rim, not one a whole turn round it.
                let turn = if turn < -0.01 { turn + core::f64::consts::TAU } else { turn };
                let mut at = STEP;
                while at < turn {
                    out.push(before.b - from + DQuat::from_axis_angle(axis, at) * from);
                    at += STEP;
                }
            }
            out.extend([span.a, span.b]);
            last = Some(*span);
        }
        out
    }

    /// Wrap angle (rad) at interior rim `i`.
    pub(crate) fn wrap(&self, i: usize) -> f64 {
        let (Some(prev), Some(curr)) = (self.spans.get(i.saturating_sub(1)), self.spans.get(i)) else {
            return 0.0;
        };
        let u0 = (prev.b - prev.a).normalize_or_zero();
        let u1 = (curr.b - curr.a).normalize_or_zero();
        kn_math::det::acos(u0.dot(u1).clamp(-1.0, 1.0))
    }

    /// Lengthening rate of span `i` at velocities `vel`.
    pub(crate) fn span_rate(&self, i: usize, bodies: &[Body], vel: &[(DVec3, DVec3)]) -> f64 {
        let (Some(s), Some(na), Some(nb)) = (self.spans.get(i), self.nodes.get(i), self.nodes.get(i + 1)) else {
            return 0.0;
        };
        let u = (s.b - s.a).normalize_or_zero();
        let (Some(ba), Some(bb)) = (bodies.get(na.body), bodies.get(nb.body)) else { return 0.0 };
        let (va, wa) = vel.get(na.body).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let (vb, wb) = vel.get(nb.body).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let pa = va + wa.cross(s.a - ba.x);
        let pb = vb + wb.cross(s.b - bb.x);
        u.dot(pb - pa)
    }

    /// After the bodies moved by `h`: the rope each turning rim carried past its tangent points moves between the
    /// spans (clamped at an empty drum's end), and any sliding rim slips once its tensions pass the Euler-Eytelwein
    /// capstan ratio `e^{μ θ}` (Beer & Johnston, *Statics*, §8.10).
    pub(crate) fn carry(&mut self, before: &[(DVec3, DQuat)], after: &[Body], h: f64) {
        let old: Vec<Span> = self.spans.clone();
        self.locate(after);
        for (i, o) in old.iter().enumerate() {
            let Some(s) = self.spans.get(i).copied() else { continue };
            let out = (s.b - s.a).normalize_or_zero();
            for (node, then, now, u) in [(i, o.a, s.a, out), (i + 1, o.b, s.b, -out)] {
                let Some(n) = self.nodes.get(node).filter(|n| turns(n)) else { continue };
                let (Some(&(x0, q0)), Some(b1)) = (before.get(n.body), after.get(n.body)) else { continue };
                let local = q0.inverse() * (then - x0);
                let moved = b1.x + b1.q * local;
                self.take(i, node, (moved - now).dot(u));
            }
            if let Some(s) = self.spans.get_mut(i) {
                s.free = s.free.max(1e-3);
            }
        }
        self.capstan_slip(h, &old);
    }

    /// Adds `carried`, rope a turning rim at `node` carried into span `k` (negative: out of it), to the span's free
    /// length: from the drum's spool at a drum, and once the spool is empty the clamp stops further payout.
    pub(crate) fn take(&mut self, k: usize, node: usize, carried: f64) {
        let Some(s) = self.spans.get_mut(k) else { return };
        if node == 0
            && let Some(sp) = self.spool.as_mut()
        {
            let paid = if carried > 0.0 { carried.min(sp.length) } else { carried };
            s.free += paid;
            sp.length = (sp.length - paid).max(0.0);
        } else {
            s.free += carried;
        }
    }

    /// Moves rope between spans for every slipping interior rim, matching the geometric lengthening of the tight span.
    fn capstan_slip(&mut self, _h: f64, old: &[Span]) {
        for i in 1..self.nodes.len().saturating_sub(1) {
            let Some(node) = self.nodes.get(i).copied() else { continue };
            if node.slip == 0 {
                continue;
            }
            let (Some(o_prev), Some(o_curr)) = (old.get(i - 1), old.get(i)) else { continue };
            let (Some(prev), Some(curr)) = (self.spans.get(i - 1).copied(), self.spans.get(i).copied()) else {
                continue;
            };
            let dl_prev = (prev.b - prev.a).length() - (o_prev.b - o_prev.a).length();
            let dl_curr = (curr.b - curr.a).length() - (o_curr.b - o_curr.a).length();
            let shift = if node.slip > 0 {
                (0.5 * (dl_curr - dl_prev)).clamp(0.0, (prev.free - 1e-3).max(0.0))
            } else {
                -(0.5 * (dl_prev - dl_curr)).clamp(0.0, (curr.free - 1e-3).max(0.0))
            };
            if shift != 0.0 {
                if let Some(a) = self.spans.get_mut(i - 1) {
                    a.free = (a.free - shift).max(1e-3);
                }
                if let Some(b) = self.spans.get_mut(i) {
                    b.free = (b.free + shift).max(1e-3);
                }
            }
        }
    }
}

/// Whether node `n` is a rim the rope turns with (a drum or a sheave on its bearing), which carries rope in and out
/// of its spans as it turns; a sliding bar does not (its capstan slip moves rope over it), nor does a point.
pub(crate) fn turns(n: &Node) -> bool {
    matches!(n.place, RopePlace::Rim { slip_friction: None, .. })
}

mod path;
#[cfg(test)]
mod tests;
