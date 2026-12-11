//! One connected part of a network (nodes joined by elements other than through the reference) and Newton's method
//! on its nodes' conservation laws, with a backtracking line search (Dennis & Schnabel, *Numerical Methods for
//! Unconstrained Optimization and Nonlinear Equations*, section 6.3) so a step from far away (a relief valve still
//! shut, a check valve at its knee) cannot overshoot.
//!
//! Parts that share no node but the reference have block-diagonal matrices, so each is solved on its own: a part
//! that has converged stops iterating while another (a switch just thrown, a fuse just blown) goes on, and the parts
//! are solved side by side, each the same whichever thread runs it.

use super::Report;
use crate::Scalar;
use crate::element::{Ctx, Domain, Element};
use kn_sparse::{Lu, SolveError};

/// Each node's shunt to the reference is its domain's `gmin` plus this fraction of its own diagonal (issue #22).
/// The factorisation does not pivot, so a part of the network joined to the reference only by its shunts (an
/// unearthed generator and a delta primary, a closed loop of pipe behind shut valves) ends on a pivot equal to the
/// sum of its shunts plus the elimination's rounding, of order ε times its largest conductance (Higham, *Accuracy
/// and Stability of Numerical Algorithms*, 2nd ed., theorem 9.3). A fixed `gmin` of 1e-12 S is no larger than the
/// rounding behind a closed breaker's 2e4 S, and the pivot came out exactly zero; a shunt of 1e-10 of the node's
/// own conductance stays six orders above it, and lets through at most a ten-billionth of the node's current.
const SHUNT_PER_DIAGONAL: f64 = 1e-10;

/// Step fractions tried by the line search.
const FRACTIONS: [f64; 6] = [1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125];

/// What a component's solve reads from the network around it.
#[derive(Clone, Copy)]
pub(crate) struct Around<'a, S: Scalar> {
    /// Every element of the network, by its global index.
    pub(crate) all: &'a [Box<dyn Element<S>>],
    pub(crate) ctx: &'a Ctx,
    pub(crate) max_iterations: u32,
}

/// A connected part of a network.
pub(crate) struct Component<S: Scalar> {
    /// Each unknown's node in the network: local unknown `k` is node `nodes[k]`.
    pub(crate) nodes: Vec<usize>,
    /// Each local node's domain; index 0 is the reference.
    pub(crate) domains: Vec<Domain>,
    /// Its elements' indices in the network, in the network's order.
    pub(crate) elements: Vec<usize>,
    /// Each element's terminals as local nodes (0 the reference).
    pub(crate) terms: Vec<Vec<usize>>,
    /// Each element's matrix entries' slots in `lu` (row-major over its terminals, `usize::MAX` where a terminal is
    /// the reference), and each unknown's diagonal slot.
    pub(crate) slots: Vec<Vec<usize>>,
    pub(crate) diagonal: Vec<usize>,
    pub(crate) lu: Lu<S>,
    /// Each local node's potential; `x[0]` is the reference's zero.
    pub(crate) x: Vec<S>,
    /// Each nonlinear element's terminal potentials where it was last linearised, for its step limit
    /// ([`Element::limit`]); empty for an element not yet linearised.
    pub(crate) linearised: Vec<Vec<S>>,
    /// The same as a stamp finds them, kept as `linearised` only when its point is taken: a line search's trial
    /// limits from the last point taken, not from the trial before it.
    trial: Vec<Vec<S>>,
    /// Each unknown's shunt to the reference at the last stamp (`gmin` scaled to its diagonal).
    pub(crate) shunts: Vec<f64>,
    /// Whether any of its elements' ports has been given a motion (its Jacobian is then needed factorised).
    pub(crate) ports: bool,
    /// The scaled residual at the present potentials, when the last Newton step left it known (its last stamp was at
    /// them) and nothing has moved them since.
    pub(crate) residual_here: Option<f64>,
    /// The linear elements' part of this solve's stamps, from its first (see [`Linear`]), and whether the last stamp
    /// took its flows from it.
    linear: Option<Linear<S>>,
    cached: bool,
}

/// The linear elements' part of one solve's stamps. A linear element's Jacobian is fixed through a solve and its
/// flows are affine in the potentials, `f(x) = f(x₀) + J (x − x₀)`, so its stamp at the solve's first potentials
/// `x₀` serves every later Newton iteration and line-search trial: their matrix starts from the linear elements'
/// summed entries and their flows from one sparse product, and only the nonlinear elements are evaluated again. A
/// harness of 15,000 elements, a fifth of them nonlinear, took three iterations a step and spent most of its
/// network time stamping the same lamps and cables.
///
/// The carried flows keep the rounding of those at `x₀`: where they were far larger than at the answer, what is left
/// after they cancel can outweigh the answer's own residual. In a fuzzed circuit (seed 200014; reduced, a 12 V lamp
/// across 48 cells, test `a_floating_circuit_with_a_lamp_across_its_cells_converges_every_step`) the carried flows
/// differed from those evaluated afresh by up to 7e-4 of the tolerance, against a residual of 1e-4 to 6e-4; through
/// the floating nodes' gigohm paths that moved its Newton steps 80 to 400 times their tolerance, and it ran out its
/// iterations. So a solve whose residual is within tolerance while its step is not stamps its linear elements again,
/// from where it is.
struct Linear<S: Scalar> {
    /// Their summed matrix entries, as [`Lu::values`] stores them.
    values: Vec<S>,
    /// Their summed diagonal, each unknown's.
    diagonal: Vec<S>,
    /// Their flows into each local node at `x`, and `x`.
    sums: Vec<S>,
    x: Vec<S>,
}

impl<S: Scalar> Component<S> {
    /// A component of `nodes` (sorted network indices) and `elements`, `local` mapping each network node to its
    /// local index (0 for the reference).
    pub(crate) fn new(
        nodes: Vec<usize>,
        elements: Vec<usize>,
        all: &[Box<dyn Element<S>>],
        domains: &[Domain],
        local: &[usize],
    ) -> Self {
        let terms: Vec<Vec<usize>> = elements
            .iter()
            .map(|&g| {
                all.get(g).map_or_else(Vec::new, |e| {
                    e.terminals().iter().map(|t| local.get(t.0).copied().unwrap_or(0)).collect()
                })
            })
            .collect();
        let mut pairs = Vec::new();
        for t in &terms {
            for &a in t.iter().filter(|&&a| a != 0) {
                for &b in t.iter().filter(|&&b| b != 0) {
                    pairs.push((a - 1, b - 1));
                }
            }
        }
        let lu = Lu::symbolic(nodes.len(), &pairs);
        let slots = terms
            .iter()
            .map(|t| {
                t.iter()
                    .flat_map(|&a| t.iter().map(move |&b| (a, b)))
                    .map(|(a, b)| if a == 0 || b == 0 { None } else { lu.slot(a - 1, b - 1) }.unwrap_or(usize::MAX))
                    .collect()
            })
            .collect();
        let diagonal = (0..nodes.len()).map(|i| lu.slot(i, i).unwrap_or(usize::MAX)).collect();
        let mut local_domains = vec![Domain::Electric];
        local_domains.extend(nodes.iter().map(|&n| domains.get(n).copied().unwrap_or(Domain::Electric)));
        Self {
            x: vec![S::ZERO; nodes.len() + 1],
            linearised: vec![Vec::new(); elements.len()],
            trial: vec![Vec::new(); elements.len()],
            nodes,
            domains: local_domains,
            elements,
            terms,
            slots,
            diagonal,
            lu,
            shunts: Vec::new(),
            ports: false,
            residual_here: None,
            linear: None,
            cached: false,
        }
    }

    /// Takes its potentials from the network's.
    pub(crate) fn gather(&mut self, x: &[S]) {
        for (xi, &n) in self.x.iter_mut().skip(1).zip(&self.nodes) {
            *xi = x.get(n).copied().unwrap_or(S::ZERO);
        }
    }

    /// Puts its potentials into the network's.
    pub(crate) fn scatter(&self, x: &mut [S]) {
        for (&xi, &n) in self.x.iter().skip(1).zip(&self.nodes) {
            if let Some(g) = x.get_mut(n) {
                *g = xi;
            }
        }
    }

    /// The largest conservation error at the present potentials, scaled by each node's tolerance, from the
    /// elements' own flows (and the shunts to the reference).
    pub(crate) fn scaled_residual(&self, around: Around<'_, S>) -> f64 {
        let mut sums = vec![S::ZERO; self.x.len()];
        let (mut v, mut f, mut j) = (Vec::new(), Vec::new(), Vec::new());
        for (&g, t) in self.elements.iter().zip(&self.terms) {
            let Some(e) = around.all.get(g) else { continue };
            self.evaluate_at(e.as_ref(), around.ctx, t, &mut v, &mut f, &mut j);
            add_flows(&mut sums, t, &f);
        }
        let mut residual = 0.0;
        for (i, (d, s)) in self.domains.iter().zip(&sums).enumerate().skip(1) {
            let shunt = self.shunts.get(i - 1).copied().unwrap_or_else(|| d.gmin());
            let sum = *s + S::real(shunt) * self.x.get(i).copied().unwrap_or(S::ZERO);
            residual = kn_math::det::max(residual, sum.magnitude() / d.flow_tolerance());
        }
        residual
    }

    /// One element's flows and Jacobian at the present potentials.
    fn evaluate_at(&self, e: &dyn Element<S>, ctx: &Ctx, t: &[usize], v: &mut Vec<S>, f: &mut Vec<S>, j: &mut Vec<S>) {
        let n = t.len();
        v.clear();
        v.extend(t.iter().map(|&k| self.x.get(k).copied().unwrap_or(S::ZERO)));
        f.clear();
        f.resize(n, S::ZERO);
        j.clear();
        j.resize(n * n, S::ZERO);
        e.eval(ctx, v, f, j);
    }

    /// Newton's method from the present potentials.
    pub(crate) fn newton(&mut self, around: Around<'_, S>) -> Result<Report, SolveError> {
        self.residual_here = None;
        self.linear = None;
        let nonlinear = self.elements.iter().any(|&g| around.all.get(g).is_some_and(|e| e.nonlinear()));
        let mut lu = core::mem::replace(&mut self.lu, Lu::symbolic(0, &[]));
        let mut report = Report { unknowns: lu.len(), stored: lu.stored(), ..Report::default() };
        let result = self.iterate(&mut lu, nonlinear, around, &mut report);
        self.lu = lu;
        result.map(|()| report)
    }

    fn iterate(
        &mut self,
        lu: &mut Lu<S>,
        nonlinear: bool,
        around: Around<'_, S>,
        report: &mut Report,
    ) -> Result<(), SolveError> {
        if !nonlinear {
            report.iterations = 1;
            let (mut step, _) = self.stamp(lu, around);
            lu.factor()?;
            lu.solve(&mut step);
            for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                *xi += s;
            }
            report.residual = self.scaled_residual(around);
            report.converged = report.residual <= 1.0;
            return Ok(());
        }
        // The last point stepped from, the step, and the residual there.
        let mut last: Option<(Vec<S>, Vec<S>, f64)> = None;
        for it in 1..=around.max_iterations {
            report.iterations = it;
            let (mut step, r) = self.evaluate(lu, last.as_ref(), around);
            report.residual = r;
            lu.factor()?;
            lu.solve(&mut step);
            let small = step
                .iter()
                .zip(self.x.iter().skip(1))
                .zip(self.domains.iter().skip(1))
                .all(|((&s, &x), d)| s.magnitude() <= d.potential_tolerance() + 1e-9 * (x + s).magnitude());
            // Converged here: every node's law holds within tolerance, and Newton's step from here, found with the
            // factorisation just made, moves no node beyond it. Confirming it by a stamp after taking that step
            // cost one more evaluation of every element each solve, a quarter of a hydraulic step's. The ports'
            // lines are solved with this Jacobian, at the answer itself (`linearise_ports`).
            if small && r <= 1.0 {
                report.converged = true;
                self.residual_here = Some(r);
                return Ok(());
            }
            // Within tolerance but still stepping, on linear flows carried from the solve's first point: their
            // rounding there may be what moves it ([`Linear`]), so the next stamp evaluates them again.
            if r <= 1.0 && self.cached {
                self.linear = None;
            }
            let from = self.x.clone();
            for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                *xi += s;
            }
            last = Some((from, step, r));
        }
        report.residual = self.scaled_residual(around);
        Ok(())
    }

    /// Stamps at the present potentials and returns the right-hand side and the residual there. If they came by a
    /// step from `last` and raised the residual, the step is halved (back to [`FRACTIONS`]' smallest) until it does
    /// not: a backtracking line search (see the module's documentation) whose trials are the next stamps
    /// themselves, so each costs one evaluation of the elements, not a residual's and then a stamp's.
    ///
    /// Each trial limits its junctions from the last point taken (see `trial`): when each trial limited from the one
    /// before, a junction floating behind a relay just closed, limited at its first stamp to near its answer, was
    /// walked up by the trials to 1.4 V, and two points followed each other for all 40 iterations (issue #45).
    fn evaluate(
        &mut self,
        lu: &mut Lu<S>,
        last: Option<&(Vec<S>, Vec<S>, f64)>,
        around: Around<'_, S>,
    ) -> (Vec<S>, f64) {
        let mut stamped = self.stamp(lu, around);
        let mut r = stamped.1;
        let Some((from, step, r0)) = last else {
            core::mem::swap(&mut self.linearised, &mut self.trial);
            return (stamped.0, r);
        };
        // A step that leaves every node within tolerance is taken whole: at a residual of rounding size the search
        // would otherwise halve the step on a floating node (behind a switch just opened) until it ran out.
        for &a in FRACTIONS.iter().skip(1) {
            if r < *r0 || r <= 1.0 || !r0.is_finite() {
                break;
            }
            for ((xi, &x0), &s) in self.x.iter_mut().skip(1).zip(from.iter().skip(1)).zip(step) {
                *xi = x0 + S::real(a) * s;
            }
            stamped = self.stamp(lu, around);
            r = stamped.1;
        }
        core::mem::swap(&mut self.linearised, &mut self.trial);
        (stamped.0, r)
    }

    /// The linear elements' stamps at the present potentials ([`Linear`]), `lu` left holding them.
    fn stamp_linear(&self, lu: &mut Lu<S>, around: Around<'_, S>) -> Linear<S> {
        lu.clear();
        let mut diagonal = vec![S::ZERO; lu.len()];
        let mut sums = vec![S::ZERO; self.x.len()];
        let (mut v, mut f, mut j) = (Vec::new(), Vec::new(), Vec::new());
        for ((&g, t), slots) in self.elements.iter().zip(&self.terms).zip(&self.slots) {
            let Some(e) = around.all.get(g).filter(|e| !e.nonlinear()) else { continue };
            self.evaluate_at(e.as_ref(), around.ctx, t, &mut v, &mut f, &mut j);
            add_flows(&mut sums, t, &f);
            let n = t.len();
            for (r, &row) in t.iter().enumerate().filter(|&(_, &row)| row != 0) {
                for (c, &col) in t.iter().enumerate() {
                    let jrc = j.get(r * n + c).copied().unwrap_or(S::ZERO);
                    if col != 0 {
                        lu.add_at(slots.get(r * n + c).copied().unwrap_or(usize::MAX), jrc);
                    }
                    if col == row
                        && let Some(d) = diagonal.get_mut(row - 1)
                    {
                        *d += jrc;
                    }
                }
            }
        }
        Linear { values: lu.values().to_vec(), diagonal, sums, x: self.x.clone() }
    }

    /// Stamps every element's Jacobian at the present potentials into the matrix and returns the right-hand side of
    /// Newton's step, `J Δx = −F(x)`, with the scaled residual there from the same evaluations. In this form a
    /// linear element's stamp is its Jacobian and its flows alone (no `J v` product a matrix entry), and a linear
    /// network's step is an iterative refinement of the last answer. A junction that limited its step adds
    /// `J (x − v)` for the potentials `v` it was stamped at. The linear elements are stamped once a solve
    /// ([`Linear`]).
    fn stamp(&mut self, lu: &mut Lu<S>, around: Around<'_, S>) -> (Vec<S>, f64) {
        let (linear, kept) = match self.linear.take() {
            Some(l) => {
                lu.set_values(&l.values);
                (l, true)
            }
            None => (self.stamp_linear(lu, around), false),
        };
        self.cached = kept;
        let mut diag = linear.diagonal.clone();
        let mut sums = linear.sums.clone();
        if kept {
            // The linear flows here: those at the first potentials and the change since, `J (x − x₀)`.
            let moved: Vec<S> = self.x.iter().zip(&linear.x).skip(1).map(|(&x, &x0)| x - x0).collect();
            let mut change = vec![S::ZERO; lu.len()];
            lu.multiply(&linear.values, &moved, &mut change);
            for (s, &d) in sums.iter_mut().skip(1).zip(&change) {
                *s += d;
            }
        }
        let mut b: Vec<S> = sums.iter().skip(1).map(|&s| S::ZERO - s).collect();
        let (mut v, mut f, mut j, mut before) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let parts =
            self.elements.iter().zip(&self.terms).zip(self.linearised.iter().zip(&mut self.trial)).zip(&self.slots);
        for (((&g, t), (last, trial)), slots) in parts {
            let Some(e) = around.all.get(g).filter(|e| e.nonlinear()) else { continue };
            let n = t.len();
            v.clear();
            v.extend(t.iter().map(|&k| self.x.get(k).copied().unwrap_or(S::ZERO)));
            // A junction that limits its step is stamped where it limited to, and its flows at `x` itself are
            // evaluated again for the residual.
            let mut at_x = false;
            if last.len() == n {
                before.clear();
                before.extend_from_slice(&v);
                e.limit(last, &mut v);
                at_x = v != before;
            }
            trial.clone_from(&v);
            f.clear();
            f.resize(n, S::ZERO);
            j.clear();
            j.resize(n * n, S::ZERO);
            e.eval(around.ctx, &v, &mut f, &mut j);
            if at_x {
                let (mut fx, mut jx) = (vec![S::ZERO; n], vec![S::ZERO; n * n]);
                e.eval(around.ctx, &before, &mut fx, &mut jx);
                add_flows(&mut sums, t, &fx);
            } else {
                add_flows(&mut sums, t, &f);
            }
            for (r, &row) in t.iter().enumerate() {
                if row == 0 {
                    continue;
                }
                let mut rhs = S::ZERO - f.get(r).copied().unwrap_or(S::ZERO);
                for (c, &col) in t.iter().enumerate() {
                    let jrc = j.get(r * n + c).copied().unwrap_or(S::ZERO);
                    if at_x {
                        let moved = before.get(c).copied().unwrap_or(S::ZERO) - v.get(c).copied().unwrap_or(S::ZERO);
                        rhs -= jrc * moved;
                    }
                    if col != 0 {
                        lu.add_at(slots.get(r * n + c).copied().unwrap_or(usize::MAX), jrc);
                    }
                    if col == row
                        && let Some(d) = diag.get_mut(row - 1)
                    {
                        *d += jrc;
                    }
                }
                if let Some(bi) = b.get_mut(row - 1) {
                    *bi += rhs;
                }
            }
        }
        self.linear = Some(linear);
        self.shunts.clear();
        let mut residual = 0.0;
        for (i, (d, y)) in self.domains.iter().skip(1).zip(&diag).enumerate() {
            let shunt = d.gmin() + SHUNT_PER_DIAGONAL * y.magnitude();
            self.shunts.push(shunt);
            lu.add_at(self.diagonal.get(i).copied().unwrap_or(usize::MAX), S::real(shunt));
            let x = self.x.get(i + 1).copied().unwrap_or(S::ZERO);
            let sum = sums.get(i + 1).copied().unwrap_or(S::ZERO) + S::real(shunt) * x;
            residual = kn_math::det::max(residual, sum.magnitude() / d.flow_tolerance());
            if let Some(bi) = b.get_mut(i) {
                *bi -= S::real(shunt) * x;
            }
        }
        (b, residual)
    }
}

/// Adds an element's terminal flows to its nodes' sums.
fn add_flows<S: Scalar>(sums: &mut [S], terms: &[usize], flows: &[S]) {
    for (&k, &fi) in terms.iter().zip(flows) {
        if let Some(s) = sums.get_mut(k) {
            *s += fi;
        }
    }
}
