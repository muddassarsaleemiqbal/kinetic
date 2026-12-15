//! A contact patch cut to the four points that hold it best: the deepest point, the point farthest from it, the
//! point that spans the largest triangle with those two, and the point that adds the most area outside that triangle
//! (Gregorius, "Robust Contact Creation for Physics Simulations", GDC 2015). Two stacked faces clip to up to eight
//! points, four of them twice over when the faces line up; four rows carry the same support and twist, and the
//! sweeps do half the work.

use kn_math::DVec3;

/// The most points a patch keeps.
pub(super) const KEEP: usize = 4;

/// Which of `points` (each a position and its signed distance, all on one patch with unit normal `n`) a patch keeps,
/// in their order: all of them when there are at most [`KEEP`], else the four found as the module says. Ties go to
/// the earlier point, so the choice never depends on anything but the points' order.
pub(super) fn keep(points: &[(DVec3, f64)], n: DVec3) -> [Option<usize>; KEEP] {
    let mut out = [None; KEEP];
    if points.len() <= KEEP {
        for (slot, i) in out.iter_mut().zip(0..points.len()) {
            *slot = Some(i);
        }
        return out;
    }
    let at = |i: usize| points.get(i).map_or(DVec3::ZERO, |p| p.0);
    let best = |score: &dyn Fn(usize) -> f64| {
        let mut pick = (0, f64::NEG_INFINITY);
        for i in 0..points.len() {
            let s = score(i);
            if s > pick.1 {
                pick = (i, s);
            }
        }
        pick.0
    };
    let a = best(&|i| points.get(i).map_or(f64::NEG_INFINITY, |p| -p.1));
    let b = best(&|i| (at(i) - at(a)).length_squared());
    // The area along `n` of the triangle `a`, `b`, `i`, signed: the third point is taken on whichever side is wider.
    let signed = |p: DVec3, q: DVec3, r: DVec3| (q - p).cross(r - p).dot(n);
    let c = best(&|i| signed(at(a), at(b), at(i)).abs());
    let turn = signed(at(a), at(b), at(c));
    // A point outside the triangle sees one of its edges turn the other way; the area it adds is that edge's.
    let added = |i: usize| {
        let p = at(i);
        let edges = [(at(a), at(b)), (at(b), at(c)), (at(c), at(a))];
        edges.iter().map(|&(e0, e1)| -signed(e0, e1, p) * turn.signum()).fold(0.0, f64::max)
    };
    let d = best(&added);
    let mut chosen = [a, b, c, d];
    chosen.sort_unstable();
    for (slot, (k, &i)) in out.iter_mut().zip(chosen.iter().enumerate()) {
        // A repeated pick (a patch with fewer than four distinct points) keeps one copy.
        if k == 0 || chosen.get(k - 1) != Some(&i) {
            *slot = Some(i);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kept(points: &[(DVec3, f64)]) -> Vec<usize> {
        keep(points, DVec3::Y).iter().flatten().copied().collect()
    }

    /// Two aligned 0.3 m faces: each corner comes twice, at depths 1 mm and 2 mm; one copy of each corner is kept,
    /// the deeper first found (hand count: the deepest is point 4, the corners opposite and beside it follow).
    #[test]
    fn aligned_faces_keep_each_corner_once() {
        let h = 0.15;
        let corners = [DVec3::new(-h, 0.0, -h), DVec3::new(h, 0.0, -h), DVec3::new(h, 0.0, h), DVec3::new(-h, 0.0, h)];
        let mut points: Vec<(DVec3, f64)> = corners.iter().map(|&p| (p, -0.001)).collect();
        points.extend(corners.iter().map(|&p| (p, -0.002)));
        let k = kept(&points);
        assert_eq!(k.len(), 4);
        let mut spots: Vec<DVec3> = k.iter().filter_map(|&i| points.get(i).map(|p| p.0)).collect();
        spots.sort_by(|p, q| p.x.total_cmp(&q.x).then(p.z.total_cmp(&q.z)));
        let mut want = corners.to_vec();
        want.sort_by(|p, q| p.x.total_cmp(&q.x).then(p.z.total_cmp(&q.z)));
        assert_eq!(spots, want);
    }

    /// A regular octagon of radius 1 (a square clipped by one turned 45°): the four kept points span a square of
    /// side √2, area 2, against the octagon's 2√2 ≈ 2.83 (hand calculation).
    #[test]
    fn octagon_keeps_its_widest_square() {
        let points: Vec<(DVec3, f64)> = (0..8)
            .map(|i| {
                let t = core::f64::consts::FRAC_PI_4 * f64::from(i);
                (DVec3::new(kn_math::det::cos(t), 0.0, kn_math::det::sin(t)), 0.0)
            })
            .collect();
        let k = kept(&points);
        assert_eq!(k.len(), 4);
        let p: Vec<DVec3> = k.iter().filter_map(|&i| points.get(i).map(|p| p.0)).collect();
        let (Some(&p0), Some(&p1), Some(&p2), Some(&p3)) = (p.first(), p.get(1), p.get(2), p.get(3)) else {
            panic!("four points");
        };
        // Shoelace over the kept points in their angular order (they come in index order, which is angular here).
        let area = 0.5 * ((p1 - p0).cross(p2 - p0).dot(DVec3::Y) + (p2 - p0).cross(p3 - p0).dot(DVec3::Y)).abs();
        assert!((area - 2.0).abs() < 1e-12, "area {area}");
    }

    /// Three points or four are kept whole.
    #[test]
    fn small_patches_are_kept_whole() {
        let points = [(DVec3::ZERO, 0.0), (DVec3::X, 0.0), (DVec3::Z, 0.0)];
        assert_eq!(kept(&points), vec![0, 1, 2]);
    }
}
