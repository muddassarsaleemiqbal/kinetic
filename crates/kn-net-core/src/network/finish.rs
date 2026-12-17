//! The commit's first half, its finish, and the step taken back to its solve's start after it.
//!
//! The commit moves the potentials along the step's linearisation to the ports' motion and finishes them by Newton's
//! method ([`Network::finish`]), then advances every element's state ([`Network::commit`]). Between the two the
//! elements are as they were at the step's start, so a caller that finds the finish far from the line it coupled the
//! ports on (its groups' departure, [`Network::departure`]) can take the network back to its solve's start
//! ([`Network::rewind`]) and solve the step again at other rates (`docs/decisions.md` §138).

use super::Network;
use super::component::Around;
use crate::Scalar;

impl<S: Scalar> Network<S> {
    /// The commit's finish: the potentials moved to each port's motion now set along the step's linearisation, and
    /// finished by Newton's method where the network is nonlinear; its imbalance and its groups' departure found. The
    /// elements' states do not advance until [`Network::commit`], which finishes first if this has not run since the
    /// solve.
    pub fn finish(&mut self) {
        self.departure = 0.0;
        self.finished = true;
        if self.refused {
            return;
        }
        kn_math::profile::phase("net: correct_for_motion", || self.correct_for_motion());
        let linearised = self.group_potentials();
        if self.settings.linear {
            self.finish_linear();
        } else {
            self.finish_newton();
        }
        self.note_departure(&linearised);
    }

    /// The linear step's finish: no Newton finish but where a part's solve fell back to Newton's method (a switching
    /// inside the step): the step is the one linear solve, moved along the ports' lines.
    fn finish_linear(&mut self) {
        let fallen = self.components.iter().filter(|c| c.newton).count();
        kn_math::profile::count("net: linear steps finished by newton", u64::try_from(fallen).unwrap_or(0));
        if fallen > 0 {
            let finished = kn_math::profile::phase("net: linear fallen newton", || {
                self.newton_where(|c, _| {
                    c.residual_here = None;
                    c.newton
                })
            });
            // A part whose whole step has no root its Newton finish reaches (a fold, whose solve took short
            // steps) commits in short steps, as the Newton step's does below: without them a crane's
            // counterbalance valves snapping in one step left its commit unconverged (issue #99).
            if let Ok(mut r) = finished {
                if !r.converged {
                    self.substep_unconverged(true, &mut r);
                }
                self.report.iterations += r.iterations;
                self.report.substeps += r.substeps;
                self.report.gave_up += r.gave_up;
                self.report.converged &= r.converged;
            }
        }
        self.imbalance = 0.0;
        for c in &mut self.components {
            c.residual_here = None;
        }
    }

    /// The Newton step's finish. A nonlinear component moved off its line: Newton finishes from there, so every
    /// node's law holds at the commit. Its matrix was factorised a moment ago, so it cannot have become singular; a
    /// failure leaves the corrected potentials in place and shows in the imbalance.
    fn finish_newton(&mut self) {
        let finished = kn_math::profile::phase("net: commit's newton", || {
            self.newton_where(|c, around| {
                // A nonlinear component the motion moved is checked by its Newton solve's first stamp, which evaluates
                // every element there anyway (`Component::checking`).
                if c.residual_here.is_none() && c.is_nonlinear(around) {
                    c.checking = true;
                    return true;
                }
                let r = c.residual_here.unwrap_or_else(|| c.scaled_residual(around));
                c.residual_here = Some(r);
                r > 1.0
            })
        });
        if let Ok(mut r) = finished {
            if !r.converged {
                self.substep_unconverged(true, &mut r);
            }
            self.report.iterations += r.iterations;
            self.report.substeps += r.substeps;
            self.report.gave_up += r.gave_up;
            self.report.converged &= r.converged;
            self.report.residual = kn_math::det::max(self.report.residual, r.residual);
        }
        let around = Around::new(&self.elements, &self.ctx, &self.settings);
        self.imbalance = self
            .components
            .iter_mut()
            .map(|c| c.residual_here.take().unwrap_or_else(|| c.scaled_residual(around)))
            .fold(0.0, kn_math::det::max);
    }

    /// After [`Network::finish`], before [`Network::commit`]: the network taken back to where its solve began, so the
    /// step can be solved again (its ports' motion set anew first): every element as it was at the step's start
    /// (only a finish in short steps moved any), every potential and each port's secant point as they were then.
    /// A part the solve skipped as latent is as it was, and its lines are kept for the next solve to serve again, as
    /// the last commit kept them. A part the solve did solve is no longer ready to be skipped: its latency's count of
    /// quiet solves would otherwise count this step twice. A network that finds no groups
    /// ([`Network::find_port_groups`]) keeps nothing to go back to, and nothing changes.
    pub fn rewind(&mut self) {
        if !self.grouping || !self.finished {
            return;
        }
        for (index, saved) in core::mem::take(&mut self.unwound) {
            self.restore(index, saved);
        }
        self.x.clone_from(&self.before.0);
        self.last_points.clone_from(&self.before.1);
        for c in &mut self.components {
            c.gather(&self.x);
            c.commit_dt = None;
            c.residual_here = None;
            c.checking = false;
            if !c.skipped {
                c.unready();
            }
        }
        if self.settings.latency {
            self.kept_lines.clone_from(&self.lines);
            self.kept_groups.clone_from(&self.groups);
        }
        self.finished = false;
    }
}
