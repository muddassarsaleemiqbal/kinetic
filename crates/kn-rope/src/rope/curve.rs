//! The line a rope lies on, for drawing it.

use kn_body::Pose;
use kn_math::{DQuat, DVec3};

use super::{Place, Rope};

/// The most a rope turns on a rim between two points of its line, rad: 15°, a chord a hundredth of the radius off its arc.
const STEP: f64 = core::f64::consts::PI / 12.0;

impl<B: Copy + PartialEq> Rope<B> {
    /// The points of its line where it was last read and its bodies stand by `pose`, from its start to its end: each span's
    /// ends, the mass nodes it hangs on, and, on each rim it lies on, points along its arc no further than 15° apart. A
    /// rope wound more than once round a rim is given one turn's arc. Empty once it is cut.
    #[must_use]
    pub fn curve(&self, pose: impl Fn(B) -> Pose) -> Vec<DVec3> {
        let mut out: Vec<DVec3> = Vec::new();
        let mut last: Option<DVec3> = None;
        for (k, segment) in self.segments.iter().enumerate().filter(|&(k, _)| self.live(k)) {
            let circle =
                self.circle(k, &pose).filter(|_| matches!(self.nodes.get(k).map(|n| n.place), Some(Place::Rim { .. })));
            if let (Some(c), Some(before)) = (circle, last) {
                let from = c.radial(before);
                let turn = c.wrap(from, c.radial(segment.span.a));
                let out_of_plane = before - c.centre - from * c.radius;
                let mut at = STEP;
                while at < turn {
                    let r = DQuat::from_axis_angle(c.axis * c.sense, at) * from;
                    out.push(c.centre + r * c.radius + out_of_plane);
                    at += STEP;
                }
            }
            if out.last() != Some(&segment.span.a) {
                out.push(segment.span.a);
            }
            out.push(segment.span.b);
            last = Some(segment.span.b);
        }
        out
    }
}
