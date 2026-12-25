//! A part struck so hard that it whips round within the step.
//!
//! A joint's rows leave room for how far its bodies' turns bend the way of the points they hold together, by the speeds the step
//! begins with (`motion.rs`). A blow changes those speeds, and the bodies are moved by the ones that come out: a chain's link struck from
//! 25 to 160 rad/s went two thirds of a radian round in a step, its joint opened by a centimetre, and shut in the shorter steps after
//! with 8 kJ that nothing had put in. So where a body comes out turning otherwise than was reckoned with, the joints on it are
//! reckoned again by how it does turn, and the change is solved for with the factor the last pass left (as in `relax.rs`), until it stands.

use kn_math::DVec3;

use crate::body::Body;
use crate::motion::{Motion, split};
use crate::rows::bends;
use crate::solver::Solver;

/// How much further or less a body may turn in the step than was reckoned with, radians, its spin about its own axle aside.
const TURNED: f64 = 0.02;
/// The least each reckoning has to draw in by to be kept.
const DRAWS: f64 = 0.7;
/// How often it is reckoned again.
const ROUNDS: usize = 8;

impl Solver {
    /// Has the joints' rows in `x` hold for the bodies' turns as they come out.
    pub(super) fn follow_whips(&mut self, x: &mut [f64]) {
        let h = self.settings.step;
        // Without its spin a body has turned no further from what was reckoned with than with it: where that is little enough for every
        // body, no joint need be looked at.
        let little = |(b, i): (&Body, usize)| (self.velocity(i, x).1 - b.w).length() * h < 0.999 * TURNED;
        let whole = |i: usize| self.group_of.get(i).copied().flatten().is_some();
        if self.bodies.iter().zip(0..).filter(|&(_, i)| whole(i)).all(little) {
            return;
        }
        let mut reckoned: Vec<DVec3> = Vec::new();
        let mut last = f64::INFINITY;
        let mut kept: Vec<f64> = Vec::new();
        let mut dx = core::mem::take(&mut self.scratch.dx);
        for _ in 0..ROUNDS {
            let rest = |i: usize, w: DVec3| {
                self.bodies.get(i).map_or(w, |b| split(b, self.axles.get(i).copied().flatten(), w).1)
            };
            let was =
                |i: usize| reckoned.get(i).copied().or_else(|| self.bodies.get(i).map(|b| b.w)).unwrap_or_default();
            let off = |i: usize| {
                if self.bodies.get(i).is_none_or(|b| b.fixed || b.asleep) {
                    return 0.0;
                }
                (rest(i, self.velocity(i, x).1) - rest(i, was(i))).length() * h
            };
            let most = self.joints.iter().flat_map(|j| [j.a, j.b]).map(off).fold(0.0, kn_math::det::max);
            // One that does not draw in is past what a step can follow: what it was before stands.
            if last.is_finite() && (most.is_nan() || most > DRAWS * last) {
                x.copy_from_slice(&kept);
                break;
            }
            if most <= TURNED || most.is_nan() {
                break;
            }
            kept.clear();
            kept.extend_from_slice(x);
            last = most;
            dx.clear();
            dx.resize(self.pattern.unknowns, 0.0);
            let first = self.pattern.dims.len() - self.rows.len();
            for (j, f) in self.joints.iter().zip(&self.scratch.frames) {
                if off(j.a) <= 0.0 && off(j.b) <= 0.0 {
                    continue;
                }
                let Some(&o) = self.pattern.offset.get(first + j.group) else { continue };
                let at = |turns: &dyn Fn(usize) -> DVec3| {
                    let goes = |i: usize| {
                        self.bodies
                            .get(i)
                            .map(|b| (b.x, Motion::at((b, self.axles.get(i).copied().flatten()), turns(i), h)))
                    };
                    let (a, b) = (goes(j.a), goes(j.b));
                    let place = |g: &Option<(DVec3, Motion)>| g.map_or(DVec3::ZERO, |g| g.0);
                    let bend = |g: Option<(DVec3, Motion)>| move |x: DVec3| g.map_or(DVec3::ZERO, |g| g.1.of(x));
                    bends(j, f, (place(&a), place(&b)), turns(j.a), [&bend(a), &bend(b)])
                };
                let (now, then) = (at(&|i| self.velocity(i, x).1), at(&was));
                let rows = self.rows.get(j.group).map_or(0, |(r, _)| r.n);
                for (d, (now, then)) in dx.iter_mut().skip(o).zip(now.iter().zip(&then)).take(rows) {
                    *d -= now - then;
                }
            }
            reckoned = (0..self.bodies.len()).map(|i| self.velocity(i, x).1).collect();
            self.factor.solve(&self.pattern, &mut dx);
            x.iter_mut().zip(&dx).for_each(|(x, d)| *x += d);
        }
        self.scratch.dx = dx;
        if !reckoned.is_empty() && !self.units.is_empty() {
            let mut vel = core::mem::take(&mut self.scratch.check_vel);
            self.settle_units(x, &mut vel);
            self.scratch.check_vel = vel;
        }
    }
}
