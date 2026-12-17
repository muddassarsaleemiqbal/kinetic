//! A component whose step's equations have no root Newton's method reaches from the step's start is stepped in
//! shorter steps of its own, as a circuit simulator cuts its time step when Newton's method fails at a time point
//! (Nagel, *SPICE2*, UCB/ERL M520, 1975, section 5.2): cut by eight where Newton's method fails, doubled where it succeeds,
//! each shorter step's states committed before the next.
//!
//! The step's backward-Euler equations fold where a fast positive feedback runs faster than the step: two
//! counterbalance valves piloted from each other's lines are one (`docs/decisions.md`, §23 to §25). Their real
//! circuit snaps to one of its stable states in a fraction of a millisecond; with the whole step the equations have no
//! root joined to the step's start, and Newton's method cycles near the fold. Short steps follow the snap; the whole
//! step's Newton's method is then tried again from where they end, and if it converges there the step is an ordinary
//! backward-Euler step, its root the one the snap leads to. If it does not, the component's elements commit over the
//! last short step, and the network reports the step converged.
//!
//! A step's states are kept as they were at its start while it is solved (its elements are copies, [`ElementClone`]):
//! the solve's short steps are undone, and the commit steps again with the ports' actual motion.

use super::{Network, Report};
use crate::Scalar;
use crate::element::{Ctx, Element};
use crate::network::component::Around;
use kn_units::Seconds;

/// The shortest step tried, as a fraction of the whole: about a microsecond at 240 Hz.
const SHORTEST: f64 = 1.0 / 4096.0;
/// How much shorter a short step is tried after one fails: SPICE2's cut of eight on a failed time point (Nagel,
/// UCB/ERL M520, 1975, section 5.2), each later success doubling it back. Halving, as it was, walked down to a
/// crane's counterbalance snap through some six failed short steps of [`ITERATIONS`] each, where a short step that
/// converges takes four to eight (scene B's folds, decisions §47); the steps after the cut are as short as the snap
/// needs or shorter, and cheap.
const CUT: f64 = 8.0;
/// Newton's iterations allowed for each short step.
const ITERATIONS: u32 = 30;
/// Short steps tried, failed or not, before a part gives up for the step: a fold is passed by cutting down to the snap
/// ([`CUT`]) and doubling back, at most four cuts and twelve doublings to [`SHORTEST`], and this allows that more
/// than twice. Without a budget a
/// part that failed at every step longer than the shortest alternated failing and succeeding there, some 4,000
/// Newton solves in one step (the round 10a review, finding 6). A part that gives up ends the step unconverged.
const ATTEMPTS: u32 = 64;

/// How a component's short steps went.
struct Stepped<S: Scalar> {
    /// The potentials at the step's end, the last short step's length, and the Newton iterations spent.
    x: Vec<S>,
    last: f64,
    iterations: u32,
    steps: u32,
    /// The last short step's residual, as a multiple of the tolerance.
    residual: f64,
}

impl<S: Scalar> Network<S> {
    /// Steps each component whose Newton's method did not converge in short steps (see the module's
    /// documentation). In the solve (`commit` false) the states go back to the step's start; in the commit they
    /// stay, and a component that could not converge with the whole step commits over its last short step.
    pub(super) fn substep_unconverged(&mut self, commit: bool, report: &mut Report) {
        for index in 0..self.components.len() {
            let Some(c) = self.components.get(index) else { continue };
            if c.converged {
                continue;
            }
            let saved = self.snapshot(index);
            let (stopped, failed) = (c.x.clone(), c.residual);
            match self.short_steps(index, commit) {
                Some(stepped) => {
                    report.iterations += stepped.iterations;
                    report.substeps += stepped.steps;
                    if let Some(c) = self.components.get_mut(index) {
                        c.counts.substeps += u64::from(stepped.steps);
                    }
                    let after = if commit { Some(self.snapshot(index)) } else { None };
                    self.restore(index, saved);
                    if let Some(c) = self.components.get_mut(index) {
                        c.x.clone_from(&stepped.x);
                    }
                    // The whole step again, from where the short steps ended.
                    let r = self.polish(index);
                    report.iterations += r.0;
                    if r.1 {
                        continue;
                    }
                    match after {
                        Some(after) => {
                            // Their state at the step's start, for a step taken again (`finish.rs`).
                            let start = if self.grouping { self.snapshot(index) } else { Vec::new() };
                            self.restore(index, after);
                            if self.grouping {
                                self.unwound.push((index, start));
                            }
                            if let Some(c) = self.components.get_mut(index) {
                                c.x = stepped.x;
                                c.commit_dt = Some(stepped.last);
                                c.converged = true;
                                c.residual_here = Some(stepped.residual);
                                c.residual = stepped.residual;
                            }
                        }
                        None => {
                            if let Some(c) = self.components.get_mut(index) {
                                c.x = stepped.x;
                                c.converged = true;
                                c.residual = stepped.residual;
                            }
                            self.refactor(index);
                        }
                    }
                }
                None => {
                    report.gave_up += 1;
                    self.restore(index, saved);
                    if let Some(c) = self.components.get_mut(index) {
                        c.x = stopped;
                        c.converged = false;
                        c.residual = failed;
                    }
                    self.refactor(index);
                }
            }
        }
        report.converged = self.components.iter().all(|c| c.converged);
        // The residual the step ends with, not the failed whole step's: a step its short steps carried read
        // "converged" beside a residual of ten million tolerances (the round 10a review, finding 7).
        report.residual = self.components.iter().map(|c| c.residual).fold(0.0, kn_math::det::max);
        for c in &self.components {
            c.scatter(&mut self.x);
        }
    }

    /// Copies of a component's elements.
    fn snapshot(&self, index: usize) -> Vec<Box<dyn Element<S>>> {
        let Some(c) = self.components.get(index) else { return Vec::new() };
        c.elements.iter().filter_map(|&g| self.elements.get(g).map(|e| e.clone_box())).collect()
    }

    /// Puts a component's elements back from copies.
    pub(super) fn restore(&mut self, index: usize, saved: Vec<Box<dyn Element<S>>>) {
        let Some(c) = self.components.get(index) else { return };
        for (&g, e) in c.elements.iter().zip(saved) {
            if let Some(slot) = self.elements.get_mut(g) {
                *slot = e;
            }
        }
    }

    /// Newton's method on a component over the whole step from its present potentials: its iterations and whether it
    /// converged.
    fn polish(&mut self, index: usize) -> (u32, bool) {
        let around = Around::plain(&self.elements, &self.ctx, self.settings.max_iterations);
        let Some(c) = self.components.get_mut(index) else { return (0, false) };
        match c.newton(around) {
            Ok(r) => (r.iterations, r.converged),
            Err(_) => (0, false),
        }
    }

    /// A component's Jacobian factorised over the whole step at its present potentials, for its ports' lines.
    fn refactor(&mut self, index: usize) {
        let around = Around::plain(&self.elements, &self.ctx, self.settings.max_iterations);
        if let Some(c) = self.components.get_mut(index) {
            c.refactor(around);
        }
    }

    /// Steps a component from the step's start to its end in short steps, committing each but the last; `None` if a
    /// step shorter than [`SHORTEST`] would be needed, or more than [`ATTEMPTS`] tried. In the commit, the ports' travel at the step's start is their
    /// travel at its end less their mean rate's; in the solve it is their present travel.
    fn short_steps(&mut self, index: usize, commit: bool) -> Option<Stepped<S>> {
        let dt = self.ctx.dt.value();
        let omega = self.ctx.omega;
        let max_iterations = ITERATIONS;
        let c = self.components.get_mut(index)?;
        // Each port's element, rate, travel now, and travel at the step's start.
        let ports: Vec<(usize, f64, f64, f64)> = c
            .elements
            .iter()
            .filter_map(|&g| {
                let e = self.elements.get(g)?;
                e.port()?;
                let (rate, at) = e.motion();
                Some((g, rate, at, if commit { at - rate * dt } else { at }))
            })
            .collect();
        c.x.clone_from(&c.start);
        let (mut t, mut h, mut iterations, mut steps) = (0.0, dt / 2.0, 0, 0);
        let mut v = Vec::new();
        for _ in 0..ATTEMPTS {
            // The last short step ends exactly at the step's end.
            let last = t + h >= dt * (1.0 - 1e-12);
            if last {
                h = dt - t;
            }
            let ctx = Ctx { dt: Seconds::new(h), omega };
            let around = Around::plain(&self.elements, &ctx, max_iterations);
            let begin = c.x.clone();
            let r = c.newton(around);
            iterations += r.as_ref().map_or(0, |r| r.iterations);
            if !c.converged {
                // The caller puts the elements back as they were.
                c.x = begin;
                if h <= dt * SHORTEST * (1.0 + 1e-12) {
                    return None;
                }
                h = kn_math::det::max(h / CUT, dt * SHORTEST);
                continue;
            }
            steps += 1;
            if last {
                for &(g, rate, at, _) in &ports {
                    if let Some(e) = self.elements.get_mut(g) {
                        e.set_motion(rate, at);
                    }
                }
                let residual = r.map_or(f64::INFINITY, |r| r.residual);
                return Some(Stepped { x: c.x.clone(), last: h, iterations, steps, residual });
            }
            t += h;
            for &(g, rate, _, start) in &ports {
                if let Some(e) = self.elements.get_mut(g) {
                    e.set_motion(rate, start + rate * t);
                }
            }
            for (&g, terms) in c.elements.iter().zip(&c.terms) {
                let Some(e) = self.elements.get_mut(g) else { continue };
                v.clear();
                v.extend(terms.iter().map(|&k| c.x.get(k).copied().unwrap_or(S::ZERO)));
                e.commit(&ctx, &v);
            }
            h = kn_math::det::min(2.0 * h, dt - t);
        }
        None
    }
}
