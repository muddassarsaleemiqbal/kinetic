//! Re-sweeps across constraints in the relaxing pass (#84): each constraint settles against its neighbours' last
//! impulses, and one pass over a deep pile leaves those under it moving again as the ones above them settle; G's pile
//! of 2,022 bars crept at 1–2 cm/s and never slept. A global outer loop to convergence would run to its cap every
//! step in any pile (some constraint always moves), so the loop is residual-driven, as a block Gauss-Seidel
//! method's outer iteration is when it sweeps only the blocks whose neighbours changed (Saad, *Iterative Methods for
//! Sparse Linear Systems*, 2nd ed., 2003, section 12.4, on the multicolour block sweeps; Erleben, "Velocity-based
//! shock propagation for multibody dynamics animation", *ACM TOG* 26, 2007, for the contact piles that need it): after
//! the pass, a constraint whose bodies another constraint has since moved by more than the settling speed at its
//! points is marked, and only marked constraints are swept again, round by round, until none is or [`ROUNDS`] have
//! run. What is still marked, or did not settle in its own last sweeps, is reported unsettled.

use kn_math::DVec3;

use super::STILL;
use super::bundle::Bundle;
use super::state::BodyState;
use super::wide::LANES;

/// The most rounds of re-sweeps a relaxing pass takes: each is a pass over the thread pool's stages, some 30 µs, and
/// a marked constraint's own sweeps.
pub(crate) const ROUNDS: usize = 8;

impl Bundle {
    /// Keeps each lane's bodies' velocities as its relaxing sweeps leave them.
    pub(crate) fn keep_seen(&mut self, state: &[BodyState]) {
        for ((seen, &a), &b) in self.seen.iter_mut().zip(&self.a).zip(&self.b) {
            let [va, wa] = velocities(state, a);
            let [vb, wb] = velocities(state, b);
            *seen = [va, wa, vb, wb];
        }
    }

    /// Marks each present lane whose bodies have moved since its last sweeps by more than the settling speed at its
    /// points: `|Δv| + |Δω| r`, `r` the farthest of its points from the body's centre, bounds how much any point's
    /// velocity changed.
    pub(crate) fn mark(&mut self, state: &[BodyState]) {
        let used = self.used();
        let (mut reach_a, mut reach_b) = ([0.0_f64; LANES], [0.0_f64; LANES]);
        for q in self.points.iter().take(used) {
            for (r, arm) in reach_a.iter_mut().zip(q.ra.lanes()) {
                *r = kn_math::det::max(*r, arm.length());
            }
            for (r, arm) in reach_b.iter_mut().zip(q.rb.lanes()) {
                *r = kn_math::det::max(*r, arm.length());
            }
        }
        for (lane, marked) in self.marked.iter_mut().enumerate() {
            let (Some(&a), Some(&b), Some(seen), Some(&count)) =
                (self.a.get(lane), self.b.get(lane), self.seen.get(lane), self.count.get(lane))
            else {
                continue;
            };
            let [sva, swa, svb, swb] = *seen;
            let [va, wa] = velocities(state, a);
            let [vb, wb] = velocities(state, b);
            let (ra, rb) = (reach_a.get(lane).copied().unwrap_or(0.0), reach_b.get(lane).copied().unwrap_or(0.0));
            let moved = |v: DVec3, sv: DVec3, w: DVec3, sw: DVec3, r: f64| (v - sv).length() + (w - sw).length() * r;
            let most = kn_math::det::max(moved(va, sva, wa, swa, ra), moved(vb, svb, wb, swb, rb));
            *marked = count > 0 && most > super::solve::SETTLED;
        }
    }

    /// Whether any lane is marked for another sweep.
    pub(crate) fn any_marked(&self) -> bool {
        self.marked.iter().any(|&m| m)
    }

    /// The present lanes left unsettled: open at the end of their own last sweeps, or marked.
    pub(crate) fn unsettled(&self) -> u64 {
        self.open.iter().zip(&self.marked).zip(&self.count).map(|((&o, &m), &c)| u64::from(c > 0 && (o || m))).sum()
    }
}

/// A packed body's velocity and angular velocity (zero for a still side).
fn velocities(state: &[BodyState], body: u32) -> [DVec3; 2] {
    if body == STILL {
        return [DVec3::ZERO; 2];
    }
    usize::try_from(body).ok().and_then(|i| state.get(i)).map_or([DVec3::ZERO; 2], |s| [s.v.get(), s.w.get()])
}
