//! The support polygon: the convex hull of the loaded sole points (`person-body-balance.md` §2.1).
//!
//! Andrew's monotone chain ("Another efficient algorithm for convex hulls in two dimensions", *Information
//! Processing Letters* 9(5), 1979) on the support plane's `x` and `z`, points sorted by `x`, then `z`, then their
//! index, so the same contacts give the same hull bit for bit. On a step nosing or a rung the hull collapses to a
//! segment or a point, and [`SupportPolygon::project`] handles both.

use kn_math::{DVec3, det};

/// A convex polygon on the support plane, counter-clockwise seen from above (+y), its vertices' `y` zero.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SupportPolygon {
    vertices: Vec<DVec3>,
}

/// `(b − a) × (c − a)` on x–z, seen from above: positive when `a → b → c` turns counter-clockwise.
fn cross(a: DVec3, b: DVec3, c: DVec3) -> f64 {
    (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z)
}

impl SupportPolygon {
    /// The hull of `points` (their `y` ignored). Collinear and repeated points are dropped.
    #[must_use]
    pub fn hull(points: &[DVec3]) -> Self {
        let mut sorted: Vec<(usize, DVec3)> =
            points.iter().enumerate().map(|(i, p)| (i, DVec3::new(p.x, 0.0, p.z))).collect();
        sorted.sort_by(|(i, a), (j, b)| a.x.total_cmp(&b.x).then(a.z.total_cmp(&b.z)).then(i.cmp(j)));
        sorted.dedup_by(|(_, a), (_, b)| a.x == b.x && a.z == b.z);
        if sorted.len() < 3 {
            return Self { vertices: sorted.into_iter().map(|(_, p)| p).collect() };
        }
        let mut lower: Vec<DVec3> = Vec::with_capacity(sorted.len());
        for (_, p) in &sorted {
            while lower.len() >= 2 && turn(&lower, *p) <= 0.0 {
                lower.pop();
            }
            lower.push(*p);
        }
        let mut upper: Vec<DVec3> = Vec::with_capacity(sorted.len());
        for (_, p) in sorted.iter().rev() {
            while upper.len() >= 2 && turn(&upper, *p) <= 0.0 {
                upper.pop();
            }
            upper.push(*p);
        }
        lower.pop();
        upper.pop();
        lower.extend(upper);
        Self { vertices: lower }
    }

    /// Its vertices, counter-clockwise.
    #[must_use]
    pub fn vertices(&self) -> &[DVec3] {
        &self.vertices
    }

    /// Whether it has no points: nothing is loaded.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.vertices.is_empty()
    }

    /// Its centroid (the mean of its vertices), or `None` when empty.
    #[must_use]
    pub fn centroid(&self) -> Option<DVec3> {
        let n = self.vertices.len();
        if n == 0 {
            return None;
        }
        let sum = self.vertices.iter().fold(DVec3::ZERO, |a, v| a + *v);
        Some(sum / f64::from(u32::try_from(n).unwrap_or(u32::MAX)))
    }

    /// Whether `p` (its `y` ignored) lies inside or on it. A segment or a point holds only what lies on it.
    #[must_use]
    pub fn contains(&self, p: DVec3) -> bool {
        let flat = DVec3::new(p.x, 0.0, p.z);
        self.project(flat).distance_squared(flat) <= 1e-18
    }

    /// The point of it nearest `p` (its `y` ignored): `p` itself when inside, otherwise the nearest point on its
    /// boundary. `p` flattened when it is empty.
    #[must_use]
    pub fn project(&self, p: DVec3) -> DVec3 {
        let flat = DVec3::new(p.x, 0.0, p.z);
        match self.vertices.as_slice() {
            [] => flat,
            [a] => *a,
            [a, b] => nearest_on_segment(flat, *a, *b),
            vs => {
                let inside = edges(vs).all(|(a, b)| cross(a, b, flat) >= 0.0);
                if inside {
                    return flat;
                }
                let mut best = flat;
                let mut best_d = f64::INFINITY;
                for (a, b) in edges(vs) {
                    let q = nearest_on_segment(flat, a, b);
                    let d = q.distance_squared(flat);
                    if d < best_d {
                        best_d = d;
                        best = q;
                    }
                }
                best
            }
        }
    }

    /// How far `p` lies outside it, m: zero inside.
    #[must_use]
    pub fn distance_outside(&self, p: DVec3) -> f64 {
        let flat = DVec3::new(p.x, 0.0, p.z);
        det::sqrt(self.project(flat).distance_squared(flat))
    }
}

/// The turn of the hull's last two points to `p`.
fn turn(chain: &[DVec3], p: DVec3) -> f64 {
    match chain {
        [.., a, b] => cross(*a, *b, p),
        _ => 0.0,
    }
}

/// Each edge, the last closing back to the first.
fn edges(vs: &[DVec3]) -> impl Iterator<Item = (DVec3, DVec3)> + '_ {
    vs.iter().zip(vs.iter().cycle().skip(1)).map(|(a, b)| (*a, *b))
}

/// The point of segment `a`–`b` nearest `p`.
fn nearest_on_segment(p: DVec3, a: DVec3, b: DVec3) -> DVec3 {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 <= 0.0 {
        return a;
    }
    let t = det::clamp((p - a).dot(ab) / len2, 0.0, 1.0);
    a + ab * t
}
