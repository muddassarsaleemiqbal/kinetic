//! Keeping a few touches of many: at most four on each face the ground pushes along.
//!
//! A box flat on flat ground touches along all its bottom edges; four of those points carry it as well as all of
//! them, and every extra row is redundant work in the block solve. Each group of touches along one normal keeps its
//! deepest point, the point farthest from it, the one that makes the largest triangle with those two and the one that
//! adds the most area to it: the reduction of Gregorius, "Robust Contact Creation for Physics Simulations", GDC 2015,
//! as Box2D and Bullet keep a manifold. The order is fixed (the first of equals is kept), so the result never depends
//! on anything but the touches.

use kn_math::DVec3;

use super::touch::Touch;

/// The touches kept, at most four along each normal, in the order found.
pub(crate) fn reduce(touches: &[Touch]) -> Vec<Touch> {
    let mut groups: Vec<(DVec3, Vec<Touch>)> = Vec::new();
    for t in touches {
        match groups.iter_mut().find(|(n, _)| n.dot(t.normal) > 0.999_999) {
            Some((_, g)) => g.push(*t),
            None => groups.push((t.normal, vec![*t])),
        }
    }
    let mut out = Vec::new();
    for (normal, g) in groups {
        out.extend(four(&g, normal));
    }
    out
}

fn four(g: &[Touch], normal: DVec3) -> Vec<Touch> {
    if g.len() <= 4 {
        return g.to_vec();
    }
    let first = best(g, |t| -t.gap);
    let Some(a) = first.and_then(|i| g.get(i)).copied() else { return Vec::new() };
    let second = best(g, |t| (t.point - a.point).length_squared());
    let Some(b) = second.and_then(|i| g.get(i)).copied() else { return vec![a] };
    let area = |p: DVec3, q: DVec3, r: DVec3| (q - p).cross(r - p).dot(normal);
    let third = best(g, |t| area(a.point, b.point, t.point).abs());
    let Some(c) = third.and_then(|i| g.get(i)).copied() else { return vec![a, b] };
    // The fourth adds the most area on the other side of the triangle's edges from it.
    let sign = if area(a.point, b.point, c.point) >= 0.0 { 1.0 } else { -1.0 };
    let gain = |t: &Touch| {
        let edges = [(a.point, b.point), (b.point, c.point), (c.point, a.point)];
        edges.iter().map(|&(p, q)| -sign * area(p, q, t.point)).fold(0.0, f64::max)
    };
    let fourth = best(g, gain);
    let mut out = vec![a, b, c];
    if let Some(d) = fourth.and_then(|i| g.get(i)).filter(|t| gain(t) > 0.0) {
        out.push(*d);
    }
    out
}

/// The index of the first touch with the greatest `score`.
fn best(g: &[Touch], score: impl Fn(&Touch) -> f64) -> Option<usize> {
    let mut out: Option<(usize, f64)> = None;
    for (i, t) in g.iter().enumerate() {
        let s = score(t);
        if out.is_none_or(|(_, b)| s > b) {
            out = Some((i, s));
        }
    }
    out.map(|(i, _)| i)
}
