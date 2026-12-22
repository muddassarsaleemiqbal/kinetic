//! A wheel's or a rail's cross-section.
//!
//! A section is drawn as a `kn-align` plan of lines and arcs in its own plane, as the standards draw their profiles
//! (EN 13674-1 draws a rail head as arcs of given radii; EN 13715 a wheel as its tread, flange root and flange), and
//! sampled every few hundredths of a millimetre. A wheel's plane is `(u, r)`: `u` across the tread, positive towards
//! the field side, from its taping line, and `r` the radius. A rail's is `(v, h)`: `v` across the head, positive
//! towards the field side, and `h` its height.

use kn_align::Plan;
use kn_units::Meters;

/// A sampled section.
#[derive(Clone, Debug, PartialEq)]
pub struct Section {
    points: Vec<[f64; 2]>,
}

/// No section is sampled finer than this many points.
const MOST: f64 = 200_000.0;

impl Section {
    /// `plan` sampled every `step` along its length, both ends included; `None` for a step that is not positive.
    #[must_use]
    pub fn new(plan: &Plan, step: Meters) -> Option<Self> {
        let (length, h) = (plan.length().value(), step.value());
        if h.is_nan() || h <= 0.0 {
            return None;
        }
        let count = (length / h).ceil().clamp(1.0, MOST);
        let mut points = Vec::new();
        let mut i = 0.0;
        while i <= count {
            let at = plan.sample(Meters::new(length * i / count));
            points.push([at.pose.x.value(), at.pose.z.value()]);
            i += 1.0;
        }
        Some(Section { points })
    }

    /// The section through `points`, as finely sampled as [`Self::new`]'s.
    pub(crate) const fn through(points: Vec<[f64; 2]>) -> Self {
        Section { points }
    }

    /// Its points, in drawing order.
    #[must_use]
    pub fn points(&self) -> &[[f64; 2]] {
        &self.points
    }
}
