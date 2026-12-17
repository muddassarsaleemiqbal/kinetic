//! A span's own weight (#64): the rope between two tangent points weighs its mass a metre times its free length, `w L`,
//! and hangs half of it on each of the two bodies it runs between.
//!
//! A flexible rope hanging under its own weight is a catenary, whose tension grows with height: between two points
//! `Δh` apart it differs by exactly `w Δh` (`w` its weight a metre; Irvine, *Cable Structures*, 1981, chapter 2,
//! from the vertical balance of an element, `d(T dy/ds)/ds = w`). Taut, its sag is small (its chord tension `T` far
//! above `w L`), and to first order in `w L / T` the span is its straight chord carrying `T`, the row's impulse,
//! with half its weight at each end: the force on the upper body, `T u + W / 2` (`W = w L g / |g|` down), is the
//! tension there, `T + w Δh / 2` to first order, and the lower body's `T − w Δh / 2`, so the two differ by `w Δh`.
//! At a rim, half the weight at the tangent point turns it as the end tension's extra pull at its radius does.
//! Where the sag matters (a slack or long span) the hybrid wire model puts mass nodes along it (Servin, Lacoursière,
//! Teichmann and Nordfelth, *IEEE TVCG* 17(7), 2011; `nodes.rs`), and a span's half on a mass node is that node's mass.

use kn_math::DVec3;

use super::Rope;

impl<B: Copy> Rope<B> {
    /// Segment `k`'s mass, kg: its mass a metre times its free length (none for a segment that holds no rope, its rim
    /// off the path, `leave.rs`).
    #[must_use]
    pub fn mass(&self, k: usize) -> f64 {
        if !self.live(k) {
            return 0.0;
        }
        self.segments.get(k).map_or(0.0, |s| self.density * s.free)
    }

    /// The forces segment `k` puts on the bodies at its two ends as last solved, world, N, under gravity `g`: its
    /// tension along it, pulling each towards the other, and half its weight each (see the module).
    #[must_use]
    pub fn end_forces(&self, k: usize, g: DVec3) -> [DVec3; 2] {
        let Some(s) = self.segments.get(k) else { return [DVec3::ZERO; 2] };
        let pull = s.span.direction() * s.tension();
        let half = g * (0.5 * self.mass(k));
        [pull + half, half - pull]
    }

    /// Segment `k`'s tension at its two ends, N: the magnitudes of [`Rope::end_forces`]. The upper end's is the
    /// higher, by the span's weight a metre times their difference in height, to first order.
    #[must_use]
    pub fn end_tensions(&self, k: usize, g: DVec3) -> [f64; 2] {
        self.end_forces(k, g).map(DVec3::length)
    }

    /// Each span's weight, half at each of its tangent points: `(body, point, force)`, world, appended to `out`. A mass
    /// node's half is not among them: it is the node's own mass, which gravity moves with the node (`nodes.rs`).
    pub fn weights(&self, g: DVec3, out: &mut Vec<(B, DVec3, DVec3)>) {
        if self.density <= 0.0 {
            return;
        }
        for (k, s) in self.segments.iter().enumerate() {
            let (Some((a, b)), Some(j)) = (self.ends(k), self.next_on(k)) else { continue };
            let half = g * (0.5 * self.mass(k));
            if half == DVec3::ZERO {
                continue;
            }
            if !self.is_mass(k) {
                out.push((a, s.span.a, half));
            }
            if !self.is_mass(j) {
                out.push((b, s.span.b, half));
            }
        }
    }
}
