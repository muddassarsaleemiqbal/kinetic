//! Keeping a few touches of many: at most four on each face the ground pushes along.
//!
//! A box flat on flat ground touches along all its bottom edges; four of those points carry it as well as all of
//! them, and every extra row is redundant work in the block solve. Each group of touches along one normal keeps its
//! deepest point, the point farthest from it, the one that makes the largest triangle with those two and the one that
//! adds the most area to it: the reduction of Gregorius, "Robust Contact Creation for Physics Simulations", GDC 2015,
//! as Box2D and Bullet keep a manifold. Of touches as deep as the deepest, within [`ALIKE`], it starts at the outermost: begun at one in the middle of
//! an edge, a hair deeper than the corners, the four leave a corner out, and a slab pressed there tips into the ground over it
//! (`docs/decisions.md` §1681). The order is fixed (the first of equals is kept), so the result never depends on anything but the touches.

use kn_math::DVec3;

use super::touch::Touch;

/// How much shallower than the deepest a touch may be and still count as deep as it, m: a fifth of the way a touch is seen ahead.
const ALIKE: f64 = 1e-3;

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
    let deepest = g.iter().map(|t| t.gap).fold(f64::INFINITY, f64::min);
    let count = f64::from(u32::try_from(g.len()).unwrap_or(u32::MAX));
    let middle = g.iter().fold(DVec3::ZERO, |sum, t| sum + t.point) / count;
    let out = |t: &Touch| if t.gap <= deepest + ALIKE { (t.point - middle).length_squared() } else { -1.0 };
    let first = best(g, out);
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

#[cfg(test)]
mod tests {
    use super::*;

    fn touch(x: f64, z: f64, gap: f64) -> Touch {
        Touch { point: DVec3::new(x, gap, z), normal: DVec3::Y, gap, key: (0, [0; 3]) }
    }

    /// A slab of 3 × 2.5 m on level ground: its corners and the points along its edges between them.
    fn slab(deep: f64) -> Vec<Touch> {
        let mut all: Vec<_> = [-1.5, 1.5].iter().flat_map(|&x| [-1.25, 1.25].map(|z| touch(x, z, 0.0))).collect();
        all.extend([-0.75, 0.75].map(|z| touch(1.5, z, -deep)));
        all
    }

    /// A point along an edge that lies a hair deeper than the corners does not take a corner's place: the four hold a load anywhere on the slab. One that
    /// the ground really stands up under, 5 mm, is kept.
    #[test]
    fn a_slab_keeps_its_corners() {
        let corners = |kept: &[Touch]| kept.iter().filter(|t| t.point.z.abs() > 1.0).count();
        for deep in [0.0, 1e-5, 5e-4] {
            let kept = reduce(&slab(deep));
            assert_eq!((kept.len(), corners(&kept)), (4, 4), "{deep}: {kept:?}");
        }
        let kept = reduce(&slab(5e-3));
        assert!(kept.len() == 4 && kept.iter().any(|t| t.gap < -4e-3), "{kept:?}");
    }
}
