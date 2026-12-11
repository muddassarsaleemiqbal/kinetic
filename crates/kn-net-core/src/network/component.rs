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
use crate::element::{Ctx, Domain, Element, Limit};
use kn_sparse::{Lu, SolveError};

/// Each node's shunt to the reference is its domain's `gmin` plus this fraction of its own diagonal (issue #22).
/// The factorisation does not pivot, so a part of the network joined to the reference only by its shunts (an
/// unearthed generator and a delta primary, a closed loop of pipe behind shut valves) ends on a pivot equal to the
/// sum of its shunts plus the elimination's rounding, of order ε times its largest conductance (Higham, *Accuracy
/// and Stability of Numerical Algorithms*, 2nd ed., theorem 9.3). A fixed `gmin` of 1e-12 S is no larger than the
/// rounding behind a closed breaker's 2e4 S, and the pivot came out exactly zero; a shunt of 1e-10 of the node's
/// own conductance stays six orders above it, and lets through at most a ten-billionth of the node's current.
const SHUNT_PER_DIAGONAL: f64 = 1e-10;

/// Iterations in which a step a junction limited is taken whole ([`Limit::Junction`]); after them the line
/// search guards it as any other, so two junctions that would hand a step back and forth cannot cycle for good.
const WHOLE_LIMITED_STEPS: u32 = 10;

/// Step fractions tried by the line search.
const FRACTIONS: [f64; 6] = [1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125];

/// The damped iterations' first damping and the factor it moves by: Marquardt's own (λ₀ = 0.01, ν = 10; "An
/// algorithm for least-squares estimation of nonlinear parameters", *J. SIAM* 11(2), 1963).
const DAMPING_START: f64 = 1e-2;
const DAMPING_FACTOR: f64 = 10.0;

/// The most damping tried: past it a step is too short to tell from none.
const DAMPING_MOST: f64 = 1e12;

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
    linear: Linear<S>,
    /// Whether `linear` holds this solve's linear stamps.
    linear_kept: bool,
    cached: bool,
    /// Whether a junction whose limit is its damping limited its step at the last stamp ([`Limit::Junction`]).
    limited: bool,
    /// Whether its next Newton solve is a commit's check: one that stops at its first point if the residual there is
    /// within tolerance, as the check would have, so the check's evaluation of every element is not made twice.
    pub(crate) checking: bool,
    /// Whether any of its elements is nonlinear, once found.
    nonlinear: Option<bool>,
    /// Buffers reused by every stamp and iteration, so a solve allocates nothing after its first.
    work: Work<S>,
}

/// A component's reused buffers.
#[derive(Default)]
struct Work<S: Scalar> {
    /// The diagonal and the flows into each node, summed by a stamp.
    diag: Vec<S>,
    sums: Vec<S>,
    /// The potentials' move since the linear stamps, and the linear flows' change along it.
    moved: Vec<S>,
    change: Vec<S>,
    /// One element's terminal potentials, flows and Jacobian; its potentials before limiting; its flows and Jacobian
    /// at those.
    v: Vec<S>,
    f: Vec<S>,
    j: Vec<S>,
    before: Vec<S>,
    fx: Vec<S>,
    jx: Vec<S>,
    /// Newton's step being found, and the last point stepped from with its step.
    step: Vec<S>,
    from: Vec<S>,
    last_step: Vec<S>,
    /// The potentials a nonlinear solve started from.
    start: Vec<S>,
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
#[derive(Default)]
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
            linear: Linear::default(),
            linear_kept: false,
            cached: false,
            limited: false,
            checking: false,
            nonlinear: None,
            work: Work::default(),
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
    pub(crate) fn scaled_residual(&mut self, around: Around<'_, S>) -> f64 {
        let w = &mut self.work;
        w.sums.clear();
        w.sums.resize(self.x.len(), S::ZERO);
        for (&g, t) in self.elements.iter().zip(&self.terms) {
            let Some(e) = around.all.get(g) else { continue };
            evaluate_at(&self.x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            add_flows(&mut w.sums, t, &w.f);
        }
        let mut residual = 0.0;
        for (i, (d, s)) in self.domains.iter().zip(&w.sums).enumerate().skip(1) {
            let shunt = self.shunts.get(i - 1).copied().unwrap_or_else(|| d.gmin());
            let sum = *s + S::real(shunt) * self.x.get(i).copied().unwrap_or(S::ZERO);
            residual = kn_math::det::max(residual, sum.magnitude() / d.flow_tolerance());
        }
        residual
    }

    /// Whether any of its elements is nonlinear.
    pub(crate) fn is_nonlinear(&mut self, around: Around<'_, S>) -> bool {
        let all = around.all;
        *self.nonlinear.get_or_insert_with(|| self.elements.iter().any(|&g| all.get(g).is_some_and(|e| e.nonlinear())))
    }

    /// Newton's method from the present potentials.
    pub(crate) fn newton(&mut self, around: Around<'_, S>) -> Result<Report, SolveError> {
        self.residual_here = None;
        self.linear_kept = false;
        let nonlinear = self.is_nonlinear(around);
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
            let mut step = core::mem::take(&mut self.work.step);
            self.stamp(lu, around, false, &mut step);
            lu.factor()?;
            lu.solve(&mut step);
            for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                *xi += s;
            }
            self.work.step = step;
            report.residual = self.scaled_residual(around);
            report.converged = report.residual <= 1.0;
            return Ok(());
        }
        // The residual at the last point stepped from (`work.from`, by `work.last_step`), once there is one.
        let mut last: Option<f64> = None;
        let checking = core::mem::take(&mut self.checking);
        self.work.start.clone_from(&self.x);
        for it in 1..=around.max_iterations {
            report.iterations = it;
            let mut step = core::mem::take(&mut self.work.step);
            let r = self.evaluate(lu, last, it, around, &mut step);
            report.residual = r;
            // A commit's check: within tolerance where the motion left it, so nothing is solved.
            if checking && it == 1 && r <= 1.0 {
                report.iterations = 0;
                report.converged = true;
                self.residual_here = Some(r);
                self.work.step = step;
                return Ok(());
            }
            let factored = lu.factor();
            if let Err(e) = factored {
                self.work.step = step;
                return Err(e);
            }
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
                self.work.step = step;
                return Ok(());
            }
            // Within tolerance but still stepping, on linear flows carried from the solve's first point: their
            // rounding there may be what moves it ([`Linear`]), so the next stamp evaluates them again.
            if r <= 1.0 && self.cached {
                self.linear_kept = false;
            }
            self.work.from.clone_from(&self.x);
            for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                *xi += s;
            }
            self.work.step = core::mem::replace(&mut self.work.last_step, step);
            last = Some(r);
        }
        // Newton's method did not settle: from the step's start again, damped.
        self.x.clone_from(&self.work.start);
        self.damped(lu, around, report)?;
        if !report.converged {
            report.residual = self.scaled_residual(around);
        }
        Ok(())
    }

    /// Newton's method damped on the diagonal, from where Newton's own method started: each iteration solves
    /// `(J + λ D) Δx = −F(x)`, `D` the Jacobian's own diagonal's magnitude. A step that lowers the residual is taken
    /// and `λ` falls tenfold; one that raises it is undone and `λ` rises tenfold, so the steps shorten and turn
    /// towards each node's own law until the residual falls (Marquardt's damping, 1963; with `λ` small the step is
    /// Newton's). Its answer satisfies `F(x) = 0` as Newton's does, so the step conserves just the same.
    ///
    /// A step whose equations fold (issue #62: two counterbalance valves on shut lines, each piloting the other's
    /// relief) has two stable roots and an unstable one between; Newton's method, its line search halving only along
    /// the same direction, was thrown from one side of the fold to the other and back for all its iterations. The
    /// damped steps never raise the residual, so they cannot cycle, and they bend towards the march of `D ẋ = −F(x)`
    /// (pseudo-transient continuation; Kelley & Keyes, *SIAM J. Numer. Anal.* 35(2), 1998), which settles on a
    /// stable root, never the one between. Only a solve that Newton's method did not settle pays for it.
    fn damped(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, report: &mut Report) -> Result<(), SolveError> {
        for l in &mut self.linearised {
            l.clear();
        }
        let mut lambda = DAMPING_START;
        // The point taken last and its residual; the trial's own residual is stamped where it stands.
        let mut taken: Option<f64> = None;
        let mut step = core::mem::take(&mut self.work.step);
        for _ in 1..=around.max_iterations {
            report.iterations += 1;
            let r = self.stamp(lu, around, true, &mut step);
            report.residual = r;
            let rejected = taken.is_some_and(|r0| !r.is_finite() || r >= r0);
            match taken {
                Some(_) if rejected => {
                    // Undone: back to the point taken, and its own stamp, with more damping.
                    self.x.clone_from(&self.work.from);
                    lambda *= DAMPING_FACTOR;
                    if lambda > DAMPING_MOST {
                        break;
                    }
                    let r0 = self.stamp(lu, around, true, &mut step);
                    report.residual = r0;
                    taken = Some(r0);
                }
                _ => {
                    core::mem::swap(&mut self.linearised, &mut self.trial);
                    if taken.is_some() {
                        lambda /= DAMPING_FACTOR;
                    }
                    taken = Some(r);
                }
            }
            let r = taken.unwrap_or(r);
            // Within tolerance, the step is Newton's own, and so is the test that it has converged.
            let damping = if r > 1.0 { lambda } else { 0.0 };
            if damping > 0.0 {
                for (&slot, d) in self.diagonal.iter().zip(&self.work.diag) {
                    lu.add_at(slot, S::real(damping * d.magnitude()));
                }
            }
            if let Err(e) = lu.factor() {
                self.work.step = step;
                return Err(e);
            }
            lu.solve(&mut step);
            let small = step
                .iter()
                .zip(self.x.iter().skip(1))
                .zip(self.domains.iter().skip(1))
                .all(|((&s, &x), d)| s.magnitude() <= d.potential_tolerance() + 1e-9 * (x + s).magnitude());
            if small && r <= 1.0 {
                report.converged = true;
                self.residual_here = Some(r);
                self.work.step = step;
                return Ok(());
            }
            self.work.from.clone_from(&self.x);
            for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                *xi += s;
            }
        }
        self.work.step = step;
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
    fn evaluate(&mut self, lu: &mut Lu<S>, last: Option<f64>, it: u32, around: Around<'_, S>, b: &mut Vec<S>) -> f64 {
        let mut r = self.stamp(lu, around, true, b);
        let Some(r0) = last else {
            core::mem::swap(&mut self.linearised, &mut self.trial);
            return r;
        };
        // A step that leaves every node within tolerance is taken whole: at a residual of rounding size the search
        // would otherwise halve the step on a floating node (behind a switch just opened) until it ran out. So is a
        // step a junction limited ([`Limit::Junction`]).
        let (from, step) = (core::mem::take(&mut self.work.from), core::mem::take(&mut self.work.last_step));
        for &a in FRACTIONS.iter().skip(1) {
            if r < r0 || r <= 1.0 || !r0.is_finite() || (self.limited && it <= WHOLE_LIMITED_STEPS) {
                break;
            }
            for ((xi, &x0), &s) in self.x.iter_mut().skip(1).zip(from.iter().skip(1)).zip(&step) {
                *xi = x0 + S::real(a) * s;
            }
            r = self.stamp(lu, around, true, b);
        }
        (self.work.from, self.work.last_step) = (from, step);
        core::mem::swap(&mut self.linearised, &mut self.trial);
        r
    }

    /// The linear elements' stamps at the present potentials ([`Linear`]), `lu` left holding them; their matrix and
    /// potentials are kept for the solve's later stamps only if `keep`.
    fn stamp_linear(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, keep: bool) {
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

    /// Stamps every element's Jacobian at the present potentials into the matrix, writes the right-hand side of
    /// Newton's step, `J Δx = −F(x)`, into `b`, and returns the scaled residual there from the same evaluations. In
    /// this form a linear element's stamp is its Jacobian and its flows alone (no `J v` product a matrix entry), and
    /// a linear network's step is an iterative refinement of the last answer. A junction that limited its step adds
    /// `J (x − v)` for the potentials `v` it was stamped at. The linear elements are stamped once a solve
    /// ([`Linear`]) when `keep`, as Newton's iterations do; a linear component's one stamp keeps nothing.
    fn stamp(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, keep: bool, b: &mut Vec<S>) -> f64 {
        let kept = self.linear_kept;
        if kept {
            lu.set_values(&self.linear.values);
        } else {
            self.stamp_linear(lu, around, keep);
        }
        self.cached = kept;
        let (linear, w) = (&self.linear, &mut self.work);
        w.diag.clone_from(&linear.diagonal);
        w.sums.clone_from(&linear.sums);
        if kept {
            // The linear flows here: those at the first potentials and the change since, `J (x − x₀)`.
            w.moved.clear();
            w.moved.extend(self.x.iter().zip(&linear.x).skip(1).map(|(&x, &x0)| x - x0));
            w.change.clear();
            w.change.resize(lu.len(), S::ZERO);
            lu.multiply(&linear.values, &w.moved, &mut w.change);
            for (s, &d) in w.sums.iter_mut().skip(1).zip(&w.change) {
                *s += d;
            }
        }
        b.clear();
        b.extend(w.sums.iter().skip(1).map(|&s| S::ZERO - s));
        self.limited = false;
        let parts =
            self.elements.iter().zip(&self.terms).zip(self.linearised.iter().zip(&mut self.trial)).zip(&self.slots);
        for (((&g, t), (last, trial)), slots) in parts {
            let Some(e) = around.all.get(g).filter(|e| e.nonlinear()) else { continue };
            let n = t.len();
            w.v.clear();
            w.v.extend(t.iter().map(|&k| self.x.get(k).copied().unwrap_or(S::ZERO)));
            // A junction that limits its step is stamped where it limited to, and its flows at `x` itself are
            // evaluated again for the residual.
            let limiting = e.limiting();
            let mut at_x = false;
            if limiting != Limit::None && last.len() == n {
                w.before.clear();
                w.before.extend_from_slice(&w.v);
                e.limit(last, &mut w.v);
                at_x = w.v != w.before;
                self.limited |= at_x && limiting == Limit::Junction;
            }
            if limiting != Limit::None {
                trial.clone_from(&w.v);
            }
            zeroed(&mut w.f, n);
            zeroed(&mut w.j, n * n);
            e.eval(around.ctx, &w.v, &mut w.f, &mut w.j);
            if at_x {
                zeroed(&mut w.fx, n);
                zeroed(&mut w.jx, n * n);
                e.eval(around.ctx, &w.before, &mut w.fx, &mut w.jx);
                add_flows(&mut w.sums, t, &w.fx);
            } else {
                add_flows(&mut w.sums, t, &w.f);
            }
            for (r, &row) in t.iter().enumerate() {
                if row == 0 {
                    continue;
                }
                let mut rhs = S::ZERO - w.f.get(r).copied().unwrap_or(S::ZERO);
                for (c, &col) in t.iter().enumerate() {
                    let jrc = w.j.get(r * n + c).copied().unwrap_or(S::ZERO);
                    if at_x {
                        let moved =
                            w.before.get(c).copied().unwrap_or(S::ZERO) - w.v.get(c).copied().unwrap_or(S::ZERO);
                        rhs -= jrc * moved;
                    }
                    if col != 0 {
                        lu.add_at(slots.get(r * n + c).copied().unwrap_or(usize::MAX), jrc);
                    }
                    if col == row
                        && let Some(d) = w.diag.get_mut(row - 1)
                    {
                        *d += jrc;
                    }
                }
                if let Some(bi) = b.get_mut(row - 1) {
                    *bi += rhs;
                }
            }
        }
        self.linear_kept = keep;
        self.shunts.clear();
        let mut residual = 0.0;
        for (i, (d, y)) in self.domains.iter().skip(1).zip(&w.diag).enumerate() {
            let shunt = d.gmin() + SHUNT_PER_DIAGONAL * y.magnitude();
            self.shunts.push(shunt);
            lu.add_at(self.diagonal.get(i).copied().unwrap_or(usize::MAX), S::real(shunt));
            let x = self.x.get(i + 1).copied().unwrap_or(S::ZERO);
            let sum = w.sums.get(i + 1).copied().unwrap_or(S::ZERO) + S::real(shunt) * x;
            residual = kn_math::det::max(residual, sum.magnitude() / d.flow_tolerance());
            if let Some(bi) = b.get_mut(i) {
                *bi -= S::real(shunt) * x;
            }
        }
        residual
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

/// One element's flows and Jacobian at the potentials `x`, into `(v, f, j)`: its terminal potentials, flows and
/// Jacobian.
fn evaluate_at<S: Scalar>(
    x: &[S],
    e: &dyn Element<S>,
    ctx: &Ctx,
    t: &[usize],
    (v, f, j): (&mut Vec<S>, &mut Vec<S>, &mut Vec<S>),
) {
    let n = t.len();
    v.clear();
    v.extend(t.iter().map(|&k| x.get(k).copied().unwrap_or(S::ZERO)));
    zeroed(f, n);
    zeroed(j, n * n);
    e.eval(ctx, v, f, j);
}

/// `v` set to `n` zeros, keeping its allocation.
fn zeroed<S: Scalar>(v: &mut Vec<S>, n: usize) {
    v.clear();
    v.resize(n, S::ZERO);
}
