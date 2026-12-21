//! A route: a polyline on the ground plane, walked by arc length.

use kn_math::{DVec3, det};

/// A polyline of waypoints on the ground plane (y ignored), with each waypoint's arc length from the first.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Route {
    points: Vec<DVec3>,
    arc: Vec<f64>,
}

impl Route {
    /// A route through `points` in order (their y ignored). Repeated points add no length. `None` with fewer than
    /// two distinct points.
    #[must_use]
    pub fn new(points: &[DVec3]) -> Option<Self> {
        let mut kept: Vec<DVec3> = Vec::with_capacity(points.len());
        let mut arc: Vec<f64> = Vec::with_capacity(points.len());
        for p in points {
            let p = DVec3::new(p.x, 0.0, p.z);
            match kept.last() {
                Some(last) => {
                    let d = det::hypot(p.x - last.x, p.z - last.z);
                    if d > 1e-9 {
                        let total = arc.last().copied().unwrap_or(0.0);
                        kept.push(p);
                        arc.push(total + d);
                    }
                }
                None => {
                    kept.push(p);
                    arc.push(0.0);
                }
            }
        }
        (kept.len() >= 2).then_some(Self { points: kept, arc })
    }

    /// The route's whole length, m.
    #[must_use]
    pub fn length(&self) -> f64 {
        self.arc.last().copied().unwrap_or(0.0)
    }

    /// The point at arc length `s` (held to the route's ends) and the unit tangent there, on the ground plane.
    #[must_use]
    pub fn at(&self, s: f64) -> (DVec3, DVec3) {
        let s = det::clamp(s, 0.0, self.length());
        // The first segment whose end lies at or beyond `s`.
        let i = self.arc.partition_point(|a| *a < s).clamp(1, self.arc.len().saturating_sub(1).max(1));
        let (a, b) = (self.points.get(i - 1), self.points.get(i));
        let (sa, sb) = (self.arc.get(i - 1), self.arc.get(i));
        match (a, b, sa, sb) {
            (Some(a), Some(b), Some(sa), Some(sb)) => {
                let span = sb - sa;
                let t = if span > 0.0 { (s - sa) / span } else { 0.0 };
                let d = *b - *a;
                (*a + d * t, d / span.max(1e-12))
            }
            _ => (DVec3::ZERO, DVec3::X),
        }
    }
}
