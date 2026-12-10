//! Newton's method on the nodes' conservation laws, with a backtracking line search (Dennis & Schnabel,
//! *Numerical Methods for Unconstrained Optimization and Nonlinear Equations*, section 6.3) so a step from far away
//! (a relief valve still shut, a check valve at its knee) cannot overshoot.

use super::{Network, Report};
use crate::Scalar;
use crate::sparse::{Lu, SolveError};

/// Step fractions tried by the line search.
const FRACTIONS: [f64; 6] = [1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125];

impl<S: Scalar> Network<S> {
    /// The symbolic factorisation for the present topology, built if missing. Returns whether it was rebuilt.
    fn ensure_symbolic(&mut self) -> bool {
        if self.lu.is_some() {
            return false;
        }
        let n = self.domains.len().saturating_sub(1);
        let mut pairs = Vec::new();
        for e in &self.elements {
            let t = e.terminals();
            for a in t.iter().filter(|a| a.0 != 0) {
                for b in t.iter().filter(|b| b.0 != 0) {
                    pairs.push((a.0 - 1, b.0 - 1));
                }
            }
        }
        self.lu = Some(Lu::symbolic(n, &pairs));
        true
    }

    /// Each node's net flow into the elements (and its `gmin` shunt) at potentials `x`.
    pub(crate) fn node_sums(&self, x: &[S]) -> Vec<S> {
        let mut sums = vec![S::ZERO; x.len()];
        let (mut v, mut f, mut j) = (Vec::new(), Vec::new(), Vec::new());
        for e in &self.elements {
            let t = e.terminals();
            v.clear();
            v.extend(t.iter().map(|n| x.get(n.0).copied().unwrap_or(S::ZERO)));
            f.clear();
            f.resize(t.len(), S::ZERO);
            j.clear();
            j.resize(t.len() * t.len(), S::ZERO);
            e.eval(&self.ctx, &v, &mut f, &mut j);
            for (n, &fi) in t.iter().zip(&f) {
                if let Some(s) = sums.get_mut(n.0) {
                    *s += fi;
                }
            }
        }
        for ((s, &xi), d) in sums.iter_mut().zip(x).zip(&self.domains).skip(1) {
            *s += S::real(d.gmin()) * xi;
        }
        sums
    }

    /// The largest conservation error, scaled by each node's tolerance.
    pub(crate) fn scaled_residual(&self, x: &[S]) -> f64 {
        self.node_sums(x)
            .iter()
            .enumerate()
            .skip(1)
            .map(|(i, s)| s.magnitude() / self.domains.get(i).map_or(1.0, |d| d.flow_tolerance()))
            .fold(0.0, kn_math::det::max)
    }

    /// Stamps every element's companion model at `x` into the matrix and returns the right-hand side.
    fn stamp(&mut self, lu: &mut Lu<S>) -> Vec<S> {
        lu.clear();
        let mut b = vec![S::ZERO; lu.len()];
        let (mut v, mut f, mut j) = (Vec::new(), Vec::new(), Vec::new());
        for e in &self.elements {
            let t = e.terminals();
            let n = t.len();
            v.clear();
            v.extend(t.iter().map(|node| self.x.get(node.0).copied().unwrap_or(S::ZERO)));
            f.clear();
            f.resize(n, S::ZERO);
            j.clear();
            j.resize(n * n, S::ZERO);
            e.eval(&self.ctx, &v, &mut f, &mut j);
            for (r, row) in t.iter().enumerate() {
                if row.0 == 0 {
                    continue;
                }
                let mut rhs = S::ZERO - f.get(r).copied().unwrap_or(S::ZERO);
                for (c, col) in t.iter().enumerate() {
                    let jrc = j.get(r * n + c).copied().unwrap_or(S::ZERO);
                    rhs += jrc * v.get(c).copied().unwrap_or(S::ZERO);
                    if col.0 != 0 {
                        lu.add(row.0 - 1, col.0 - 1, jrc);
                    }
                }
                if let Some(bi) = b.get_mut(row.0 - 1) {
                    *bi += rhs;
                }
            }
        }
        for (i, d) in self.domains.iter().enumerate().skip(1) {
            lu.add(i - 1, i - 1, S::real(d.gmin()));
        }
        b
    }

    /// Newton's method from the last potentials.
    pub(super) fn newton(&mut self) -> Result<Report, SolveError> {
        let refactored = self.ensure_symbolic();
        let Some(mut lu) = self.lu.take() else { return Err(SolveError::Singular) };
        let nonlinear = self.elements.iter().any(|e| e.nonlinear());
        let mut report = Report { refactored, unknowns: lu.len(), stored: lu.stored(), ..Report::default() };
        let result = self.iterate(&mut lu, nonlinear, &mut report);
        self.lu = Some(lu);
        result.map(|()| report)
    }

    fn iterate(&mut self, lu: &mut Lu<S>, nonlinear: bool, report: &mut Report) -> Result<(), SolveError> {
        let mut r0 = if nonlinear { self.scaled_residual(&self.x) } else { f64::INFINITY };
        for it in 1..=self.settings.max_iterations {
            report.iterations = it;
            let mut b = self.stamp(lu);
            lu.factor()?;
            lu.solve(&mut b);
            if !nonlinear {
                for (xi, &bi) in self.x.iter_mut().skip(1).zip(&b) {
                    *xi = bi;
                }
                report.residual = self.scaled_residual(&self.x);
                report.converged = report.residual <= 1.0;
                return Ok(());
            }
            let step: Vec<S> = b.iter().zip(self.x.iter().skip(1)).map(|(&n, &o)| n - o).collect();
            let (x, r) = self.line_search(&step, r0);
            let small = step.iter().enumerate().all(|(i, s)| {
                let tol = self.domains.get(i + 1).map_or(1e-9, |d| d.potential_tolerance());
                s.magnitude() <= tol + 1e-9 * x.get(i + 1).map_or(0.0, |v| v.magnitude())
            });
            self.x = x;
            r0 = r;
            report.residual = r;
            if small && r <= 1.0 {
                report.converged = true;
                return Ok(());
            }
        }
        Ok(())
    }

    /// The first fraction of `step` that lowers the residual below `r0` (or the smallest fraction).
    fn line_search(&self, step: &[S], r0: f64) -> (Vec<S>, f64) {
        let mut last = (self.x.clone(), r0);
        for &a in &FRACTIONS {
            let mut x = self.x.clone();
            for (xi, &s) in x.iter_mut().skip(1).zip(step) {
                *xi += S::real(a) * s;
            }
            let r = self.scaled_residual(&x);
            if r < r0 || !r0.is_finite() {
                return (x, r);
            }
            last = (x, r);
        }
        last
    }
}
