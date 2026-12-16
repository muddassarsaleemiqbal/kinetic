//! Spawn at rest (`damage-wear-structure.md` §7.2 (3), #59): a static pre-solve that brings a freshly laid system to
//! its equilibrium before its first step, so loading a scene is not a drop. A vehicle laid touching the ground carries
//! none of its weight yet; stepped as laid, it sinks into its compliant contacts and rows over its first steps and its
//! loads overshoot its weight, ringing, as if dropped. Settled, its contacts and rows already hold it.
//!
//! The pre-solve is a quasi-static relaxation: the system stepped with every step's motion taken out, so only the
//! loads' balance moves it, the overdamped limit of dynamic relaxation (Underwood, "Dynamic relaxation", in Belytschko
//! & Hughes (eds.), *Computational Methods for Transient Analysis*, 1983, ch. 5), until nothing moves faster than
//! [`Solver::STILL`]. Its steps are no simulated time: the clock is put back.

#[cfg(test)]
mod tests;

use kn_math::DVec3;

use crate::solver::Solver;

impl Solver {
    /// [`Solver::settle`]'s bound on its steps: past it the system is left as far as it came.
    pub const SETTLE_STEPS: usize = 2000;
    /// [`Solver::settle`]'s stillness: settled when no body's step moved it faster than this (m/s, or rad/s).
    pub const STILL: f64 = 1e-4;

    /// Settles the system at rest before it starts: steps it, taking every step's motion out, until no body moved
    /// faster than `still` (m/s, or rad/s) or `most` steps have run, its contacts and rows keeping the loads they
    /// came to hold. The clock is put back, so the first step after it is still the first. Returns the steps run.
    pub fn settle(&mut self, most: usize, still: f64) -> usize {
        let time = self.time;
        let mut steps = 0;
        while steps < most {
            self.step();
            steps += 1;
            let fastest = self
                .bodies
                .iter()
                .filter(|b| !b.fixed)
                .map(|b| kn_math::det::max(b.v.length(), b.w.length()))
                .fold(0.0, kn_math::det::max);
            for b in &mut self.bodies {
                (b.v, b.w, b.prev_v, b.prev_w) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
            }
            for j in &mut self.joints {
                j.qd = 0.0;
            }
            if fastest < still {
                break;
            }
        }
        self.time = time;
        steps
    }
}
