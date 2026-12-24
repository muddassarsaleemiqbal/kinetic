//! The linear step (`Settings::linear`): a part's Jacobian stamped and factorised once, its step taken without Newton
//! iterations, and the residual it leaves.

use super::super::Report;
use super::{Around, Component, LINEAR_ACCEPT, add_flows, evaluate_at};
use crate::Scalar;
use kn_sparse::{Lu, SolveError};

impl<S: Scalar> Component<S> {
    /// A linear part's solve: one stamp, one factorisation, one step, and [`Component::refine`] while that leaves it out
    /// of tolerance.
    pub(super) fn solve_linear(
        &mut self,
        lu: &mut Lu<S>,
        around: Around<'_, S>,
        report: &mut Report,
    ) -> Result<(), SolveError> {
        report.iterations = 1;
        let mut step = core::mem::take(&mut self.work.step);
        if !self.restamp(lu, around, &mut step) {
            self.stamp(lu, around, false, &mut step);
        } else if around.check {
            self.check_restamp(lu, around, &mut step);
        }
        self.counts.factorisations += 1;
        lu.factor()?;
        lu.solve(&mut step);
        for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
            *xi += s;
        }
        self.work.step = step;
        report.residual = self.scaled_residual(around);
        self.refine(lu, around, report);
        report.converged = report.residual <= 1.0;
        // The residual just found is the one at the answer, which the commit's check would find again by
        // evaluating every element at the same potentials (bit for bit).
        if around.lean {
            self.residual_here = Some(report.residual);
        }
        self.stand(around);
        Ok(())
    }

    /// Steps a linear part's answer again on the factorisation just made while it is out of tolerance and each step
    /// halves its residual (iterative refinement; Moler, *J. ACM* 14(2), 1967). A conserved domain's shunts are in its
    /// matrix alone, so one solve from far away leaves a ten-billionth of its diagonal's flow out of balance: a pump
    /// and a motor on a 200 bar line were over their tolerance on their first step, and the step was given up. An answer
    /// within tolerance is left as it is, to the bit.
    pub(super) fn refine(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, report: &mut Report) {
        while report.residual > 1.0 && report.residual.is_finite() {
            // `scaled_residual` left every node's sum of flows in `work.sums`.
            let mut step = core::mem::take(&mut self.work.step);
            step.clear();
            for (i, (d, &sum)) in self.domains.iter().zip(&self.work.sums).enumerate().skip(1) {
                let shunt = if d.conserves() { 0.0 } else { self.shunts.get(i - 1).copied().unwrap_or(0.0) };
                step.push(S::ZERO - sum - S::real(shunt) * self.x.get(i).copied().unwrap_or(S::ZERO));
            }
            lu.solve(&mut step);
            for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                *xi += s;
            }
            let before = report.residual;
            report.iterations += 1;
            report.residual = self.scaled_residual(around);
            if !report.residual.is_finite() || report.residual > 0.5 * before {
                for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                    *xi -= s;
                }
                report.residual = self.scaled_residual(around);
                self.work.step = step;
                break;
            }
            self.work.step = step;
        }
    }

    /// The largest conservation error after a linear step `dx`, reusing the linear elements' cached stamp
    /// (`f_lin(x₀ + dx) = f_lin(x₀) + J_lin dx`) and evaluating only the nonlinear elements.
    pub(super) fn scaled_residual_after_linear(&mut self, lu: &Lu<S>, dx: &[S], around: Around<'_, S>) -> f64 {
        let (linear, w) = (&self.linear, &mut self.work);
        w.sums.clone_from(&linear.sums);
        w.change.clear();
        w.change.resize(lu.len(), S::ZERO);
        lu.multiply(&linear.values, dx, &mut w.change);
        for (s, &d) in w.sums.iter_mut().skip(1).zip(&w.change) {
            *s += d;
        }
        for ((&g, t), &is_nl) in self.elements.iter().zip(&self.terms).zip(&self.nl_flags) {
            if !is_nl {
                continue;
            }
            let Some(e) = around.all.get(g) else { continue };
            evaluate_at(&self.x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            add_flows(&mut w.sums, t, &w.f);
        }
        let mut residual = 0.0;
        for (i, (d, s)) in self.domains.iter().zip(&w.sums).enumerate().skip(1) {
            let shunt = if d.conserves() { 0.0 } else { self.shunts.get(i - 1).copied().unwrap_or_else(|| d.gmin()) };
            let sum = *s + S::real(shunt) * self.x.get(i).copied().unwrap_or(S::ZERO);
            residual = kn_math::det::max(residual, sum.magnitude() / d.flow_tolerance());
        }
        residual
    }

    /// The linear step's one solve (`Settings::linear`): stamped at the step's start, factorised, solved and taken
    /// whole, with no line search (Steihaug and Wolfbrandt 1979). Its residual at the end is found, and if it is past
    /// [`LINEAR_ACCEPT`] the part is marked for Newton's method and `false` returned; otherwise `true`.
    pub(super) fn linear_step(
        &mut self,
        lu: &mut Lu<S>,
        around: Around<'_, S>,
        report: &mut Report,
    ) -> Result<bool, SolveError> {
        report.iterations = 1;
        let mut step = core::mem::take(&mut self.work.step);
        let r = self.evaluate(lu, None, 1, around, &mut step);
        self.counts.factorisations += 1;
        let factored = lu.factor();
        if let Err(e) = factored {
            self.work.step = step;
            return Err(e);
        }
        lu.solve(&mut step);
        for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
            *xi += s;
        }
        // The plan's guard on switching (step rejection): a valve or junction that changed state inside the step
        // leaves its part's laws out of balance at the step's end by far more than the linearisation's own error, and
        // Newton finishes that part from here.
        let after = if self.linear_kept {
            self.scaled_residual_after_linear(lu, &step, around)
        } else {
            self.scaled_residual(around)
        };
        self.work.step = step;
        if after > LINEAR_ACCEPT {
            self.newton = true;
            return Ok(false);
        }
        report.residual = r.max(after);
        report.converged = true;
        Ok(true)
    }

    /// The linear elements' stamps at the present potentials ([`Linear`]), `lu` left holding them; their matrix and
    /// potentials are kept for the solve's later stamps only if `keep`.
    pub(super) fn stamp_linear(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, keep: bool) {
        self.standing.fall();
        lu.clear();
        let (lin, w) = (&mut self.linear, &mut self.work);
        lin.diagonal.clear();
        lin.diagonal.resize(lu.len(), S::ZERO);
        lin.sums.clear();
        lin.sums.resize(self.x.len(), S::ZERO);
        for ((&g, t), slots) in self.elements.iter().zip(&self.terms).zip(&self.slots) {
            let Some(e) = around.all.get(g).filter(|e| !e.nonlinear()) else { continue };
            evaluate_at(&self.x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            add_flows(&mut lin.sums, t, &w.f);
            let n = t.len();
            for (r, &row) in t.iter().enumerate().filter(|&(_, &row)| row != 0) {
                for (c, &col) in t.iter().enumerate() {
                    let jrc = w.j.get(r * n + c).copied().unwrap_or(S::ZERO);
                    if col != 0 {
                        lu.add_at(slots.get(r * n + c).copied().unwrap_or(usize::MAX), jrc);
                    }
                    if col == row
                        && let Some(d) = lin.diagonal.get_mut(row - 1)
                    {
                        *d += jrc;
                    }
                }
            }
        }
        if keep {
            lin.values.clear();
            lin.values.extend_from_slice(lu.values());
            lin.x.clone_from(&self.x);
        }
    }
}
