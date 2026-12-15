//! Newton's method on a radial part, iteration for iteration the general solver's (`component.rs`): the same
//! junction limits from the same points, the same residual and step tests, the step that passes them not taken, and
//! the same points kept for the next step and for latency. Only the linear solve differs: the tree is eliminated from
//! its leaves, so its matrix is never factorised, and the linear branches are reduced once a step.
//!
//! A child `c` hangs from its parent `p` by branches carrying `g (x_p − x_c) + c` from the parent; its own shunts and
//! the reductions of its children take `G x_c + B` from it. Current balance at the child gives
//!
//! ```text
//! x_c = (g x_p + c − B) / (g + G),   flow from the parent = (g G x_p + g B + G c) / (g + G),
//! ```
//!
//! the second an affine load on the parent in the product form, which never subtracts two nearly equal conductances
//! (a closed contact's 200 S beside a lamp's 0.3 S). This is Gaussian elimination in an order with no fill-in, a tree's
//! perfect elimination order (Rose, "A graph-theoretic study of the numerical solution of sparse positive definite
//! systems of linear equations", in *Graph Theory and Computing*, 1972; George & Liu, *Computer Solution of Large
//! Sparse Positive Definite Systems*, 1981, section 6.1).
//!
//! The clean subtrees (no nonlinear branch at or below them) are reduced once, at the first iteration. After it every
//! node satisfies its linearised balance, so an iteration's residual is nonzero only where a nonlinear branch moved
//! off its linearisation: each later iteration evaluates the nonlinear elements, reduces and back-substitutes the
//! dirty nodes (those with a nonlinear branch at or below them), and leaves the clean nodes to follow their parents
//! through their maps `x = a x_p + b`, set once the solve stops. A branch's gain `a = g / (g + G)` is at most one, so
//! a clean node's step is at most its parent's; the steps are still checked node by node at the stop, as the general
//! solver's are.
//!
//! The part goes to the general solver, from where its solve began, if an element breaks its declared branches at an
//! evaluation, a potential is not finite, the general solver would have line-searched (its residual rising from one
//! iteration to the next), or the iterations run out.

use super::super::{Around, Component, WHOLE_LIMITED_STEPS};
use super::plan::{Edge, MOST_TERMINALS, Plan, Shape};
use crate::Scalar;
use crate::element::{Ctx, Element, Limit};
use crate::network::Report;

/// The branches of one kind, by local node: those to each node's parent (the flow from the parent into them,
/// `g (x_p − x) + c`), each node's shunts (the flow out, `g x + b`), the Jacobian's diagonal, and the flows out of each
/// node where they were evaluated.
#[derive(Default)]
struct Part<S: Scalar> {
    up_g: Vec<S>,
    up_c: Vec<S>,
    shunt_g: Vec<S>,
    shunt_b: Vec<S>,
    diag: Vec<S>,
    sums: Vec<S>,
}

impl<S: Scalar> Part<S> {
    fn reset(&mut self, len: usize) {
        for v in [&mut self.up_g, &mut self.up_c, &mut self.shunt_g, &mut self.shunt_b, &mut self.diag, &mut self.sums]
        {
            zeroed(v, len);
        }
    }

    fn clear_at(&mut self, nodes: &[usize]) {
        for v in [&mut self.up_g, &mut self.up_c, &mut self.shunt_g, &mut self.shunt_b, &mut self.diag, &mut self.sums]
        {
            for &u in nodes {
                if let Some(x) = v.get_mut(u) {
                    *x = S::ZERO;
                }
            }
        }
    }

    /// Adds one element's branches, linearised at its terminal potentials `e.v` (flows `e.f`, Jacobian `e.j`), its
    /// flows at the iteration's potentials `e.fx`.
    #[expect(clippy::indexing_slicing, reason = "lengths of Part vectors and parent are verified before the loop")]
    fn add(&mut self, edges: &[Edge], parent: &[usize], e: &Evaluated<S>) -> Option<()> {
        let n = e.n;
        let len = self.up_g.len();
        if parent.len() < len
            || self.up_c.len() < len
            || self.shunt_g.len() < len
            || self.shunt_b.len() < len
            || self.diag.len() < len
            || self.sums.len() < len
        {
            return None;
        }
        for edge in edges {
            match *edge {
                Edge::Up { child, parent_side: ps, child_side: cs } => {
                    if child >= len || ps >= n || cs >= n {
                        return None;
                    }
                    let p = parent[child];
                    if p >= len {
                        return None;
                    }
                    let g = e.j[ps * n + ps];
                    let c = e.f[ps] - g * (e.v[ps] - e.v[cs]);
                    self.up_g[child] += g;
                    self.up_c[child] += c;
                    self.diag[child] += g;
                    self.diag[p] += g;
                    self.sums[p] += e.fx[ps];
                    self.sums[child] += e.fx[cs];
                }
                Edge::Shunt { node, t } => {
                    if node >= len || t >= n {
                        return None;
                    }
                    let g = e.j[t * n + t];
                    self.shunt_g[node] += g;
                    self.shunt_b[node] += e.f[t] - g * e.v[t];
                    self.diag[node] += g;
                    self.sums[node] += e.fx[t];
                }
                Edge::Ground => {}
            }
        }
        Some(())
    }
}

/// An element evaluated on the stack: where it was linearised, its flows and Jacobian there, and its flows where the
/// iteration stands (the same unless a junction limited its step).
struct Evaluated<S: Scalar> {
    n: usize,
    v: [S; MOST_TERMINALS],
    f: [S; MOST_TERMINALS],
    j: [S; MOST_TERMINALS * MOST_TERMINALS],
    fx: [S; MOST_TERMINALS],
}

impl<S: Scalar> Evaluated<S> {
    fn at(e: &dyn Element<S>, ctx: &Ctx, v: [S; MOST_TERMINALS], n: usize) -> Option<Self> {
        let (mut f, mut j) = ([S::ZERO; MOST_TERMINALS], [S::ZERO; MOST_TERMINALS * MOST_TERMINALS]);
        e.eval(ctx, v.get(..n)?, f.get_mut(..n)?, j.get_mut(..n * n)?);
        Some(Self { n, v, f, j, fx: f })
    }
}

/// Whether an element's evaluation keeps its declared branches (`Branch`): no Jacobian entry between two of them,
/// each pair `g [[1, −1], [−1, 1]]` with its flows opposite, each conductance real, finite and not negative, every
/// flow finite.
fn holds<S: Scalar>(shape: &Shape, e: &Evaluated<S>) -> bool {
    let n = shape.n;
    let at = |r: usize, c: usize| e.j.get(r * n + c).copied().unwrap_or(S::ZERO);
    let flow = |r: usize| e.f.get(r).copied().unwrap_or(S::ZERO);
    let conductance = |g: S| {
        let [re, im] = g.parts();
        re >= 0.0 && re.is_finite() && im == 0.0
    };
    // Common cases read directly without bitmask iteration: 1-terminal shunt, 2-terminal pair, 3-terminal cable
    // (pair on (0, 1) + decoupled shunt on 2).
    if n == 1 && shape.pair_count == 0 && shape.shunt_count == 1 {
        return conductance(at(0, 0)) && flow(0).finite();
    }
    if n == 2 && shape.pair_count == 1 && shape.shunt_count == 0 {
        let (g, f0) = (at(0, 0), flow(0));
        return conductance(g) && f0.finite() && at(0, 1) == -g && at(1, 0) == -g && at(1, 1) == g && flow(1) == -f0;
    }
    if n == 3
        && shape.pair_count == 1
        && shape.shunt_count == 1
        && shape.between == ((1 << 2) | (1 << 5) | (1 << 6) | (1 << 7))
    {
        let (g, f0, g2, f2) = (at(0, 0), flow(0), at(2, 2), flow(2));
        return conductance(g)
            && conductance(g2)
            && f0.finite()
            && f2.finite()
            && at(0, 1) == -g
            && at(1, 0) == -g
            && at(1, 1) == g
            && flow(1) == -f0
            && at(0, 2) == S::ZERO
            && at(1, 2) == S::ZERO
            && at(2, 0) == S::ZERO
            && at(2, 1) == S::ZERO;
    }
    let mut between = shape.between;
    while between != 0 {
        let k = usize::try_from(between.trailing_zeros()).unwrap_or(usize::MAX);
        if e.j.get(k).is_some_and(|&x| x != S::ZERO) {
            return false;
        }
        between &= between - 1;
    }
    e.f.iter().take(n).all(|f| f.finite())
        && shape.pairs.iter().take(shape.pair_count).all(|&(a, b)| {
            let g = at(a, a);
            conductance(g) && at(a, b) == -g && at(b, a) == -g && at(b, b) == g && flow(b) == -flow(a)
        })
        && shape.shunts.iter().take(shape.shunt_count).all(|&a| conductance(at(a, a)))
}

/// What the radial solve keeps between its iterations and its steps; every vector by local node.
#[derive(Default)]
pub(crate) struct Work<S: Scalar> {
    /// The linear branches, evaluated once at the solve's start, and the nonlinear ones at each iteration.
    lin: Part<S>,
    nl: Part<S>,
    /// The loads the clean children put on each node, found once a solve, and the dirty children's, each iteration.
    base_g: Vec<S>,
    base_b: Vec<S>,
    red_g: Vec<S>,
    red_b: Vec<S>,
    /// Each node's back-substitution `x = a x_parent + b`, and the potentials it gives.
    a: Vec<S>,
    b: Vec<S>,
    next: Vec<S>,
    /// Flows into the dirty children's linear branches (for the residual) and each node's step (for the stop).
    flow: Vec<S>,
    step: Vec<S>,
    /// The potentials and the junctions' points at the solve's start, put back if the part goes to the general solver.
    entry: Vec<S>,
    saved: Vec<S>,
    saved_lens: Vec<usize>,
}

/// `v` set to `n` zeros, keeping its allocation.
fn zeroed<S: Scalar>(v: &mut Vec<S>, n: usize) {
    v.clear();
    v.resize(n, S::ZERO);
}

/// How an iteration's pass goes: over every node (the first), or over the dirty nodes alone.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Pass {
    Full,
    Dirty,
}

impl<S: Scalar> Component<S> {
    /// Newton's method by the radial path, its outcome in `report`; `false`, with the part as it was, where the path
    /// does not apply (no forest, mechanical ports, a short step's solve) or hands the part to the general solver.
    pub(in crate::network::component) fn radial_newton(&mut self, around: Around<'_, S>, report: &mut Report) -> bool {
        if !around.radial || self.ports {
            return false;
        }
        let Some(plan) = self.radial.take() else { return false };
        let mut w = core::mem::take(&mut self.radial_work);
        let mut r = *report;
        let solved = self.radial_iterate(&plan, &mut w, around, &mut r).is_some();
        if solved {
            *report = r;
            self.radial_shunts(&w);
            self.radial_solves += 1;
        } else {
            self.x.clone_from(&w.entry);
            let mut offset = 0_usize;
            for (&len_s, &k) in w.saved_lens.iter().zip(&plan.nonlinear) {
                if let (Some(src), Some(p)) = (w.saved.get(offset..offset + len_s), self.linearised.get_mut(k)) {
                    p.clear();
                    p.extend_from_slice(src);
                }
                offset += len_s;
            }
            self.radial_fallbacks += 1;
        }
        self.radial = Some(plan);
        self.radial_work = w;
        solved
    }

    fn radial_iterate(
        &mut self,
        plan: &Plan,
        w: &mut Work<S>,
        around: Around<'_, S>,
        report: &mut Report,
    ) -> Option<()> {
        let len = self.x.len();
        w.entry.clone_from(&self.x);
        w.saved.clear();
        w.saved_lens.clear();
        for &k in &plan.nonlinear {
            let s = self.linearised.get(k)?;
            w.saved_lens.push(s.len());
            w.saved.extend_from_slice(s);
        }
        // The linear branches are summed afresh each solve; the nonlinear ones are cleared where they lie each
        // iteration; the rest are written before they are read.
        w.lin.reset(len);
        if w.nl.up_g.len() != len {
            w.nl.reset(len);
        }
        for v in [&mut w.base_g, &mut w.base_b, &mut w.red_g, &mut w.red_b, &mut w.a, &mut w.b, &mut w.next] {
            v.resize(len, S::ZERO);
        }
        w.flow.resize(len, S::ZERO);
        w.step.resize(len, S::ZERO);
        // The linear branches, once a solve.
        let lin_ok = kn_math::profile::phase("radial.lin", || {
            for &k in &plan.linear {
                let g = *self.elements.get(k)?;
                let t = self.terms.get(k)?;
                let e = Evaluated::at(around.all.get(g)?.as_ref(), around.ctx, self.potentials(t)?, t.len())?;
                if !holds(plan.shapes.get(k)?, &e) {
                    return None;
                }
                w.lin.add(plan.edges.get(*plan.spans.get(k)?..*plan.spans.get(k + 1)?)?, &plan.parent, &e)?;
            }
            Some(())
        });
        lin_ok?;
        if plan.nonlinear.is_empty() {
            return self.radial_linear(plan, w, around, report);
        }
        let checking = self.checking;
        let mut last: Option<f64> = None;
        for it in 1..=around.max_iterations {
            report.iterations = it;
            let pass = if it == 1 { Pass::Full } else { Pass::Dirty };
            w.nl.clear_at(&plan.touched);
            let limited = kn_math::profile::phase("radial.nl", || self.radial_linearise(plan, w, around))?;
            self.counts.stamps += 1;
            let r = kn_math::profile::phase("radial.fwd", || self.radial_forward(plan, w, pass))?;
            report.residual = r;
            if checking && pass == Pass::Full && r <= 1.0 {
                report.iterations = 0;
                return self.radial_done(report, r);
            }
            // The general solver would line-search here (`Component::evaluate`).
            if let Some(r0) = last
                && !(r < r0 || r <= 1.0 || !r0.is_finite() || (limited && it <= WHOLE_LIMITED_STEPS))
            {
                return None;
            }
            self.counts.factorisations += 1;
            let small = kn_math::profile::phase("radial.bwd", || self.radial_backward(plan, w, pass))?;
            if small
                && r <= 1.0
                && (pass == Pass::Full || kn_math::profile::phase("radial.settle", || self.radial_settle(plan, w)))
            {
                return self.radial_done(report, r);
            }
            // The step taken: every node's at the first iteration (the reference's zero is in both), the dirty
            // nodes' after it.
            if pass == Pass::Full {
                core::mem::swap(&mut self.x, &mut w.next);
            } else {
                for &u in &plan.dirty_order {
                    *self.x.get_mut(u)? = *w.next.get(u)?;
                }
            }
            last = Some(r);
        }
        None
    }

    /// A converged solve's end: the residual where it stopped, kept for the commit's check.
    fn radial_done(&mut self, report: &mut Report, r: f64) -> Option<()> {
        report.converged = true;
        report.residual = r;
        self.residual_here = Some(r);
        self.checking = false;
        Some(())
    }

    /// Each node's shunt as the last linearisation left it, as the general solver's last stamp keeps them for its
    /// residual (`Component::scaled_residual`).
    fn radial_shunts(&mut self, w: &Work<S>) {
        self.shunts.clear();
        for (u, d) in self.domains.iter().enumerate().skip(1) {
            let y = w.lin.diag.get(u).copied().unwrap_or(S::ZERO) + w.nl.diag.get(u).copied().unwrap_or(S::ZERO);
            self.shunts.push(d.gmin() + d.shunt_per_diagonal() * y.magnitude());
        }
    }

    /// A linear part's solve, as the general solver's: one solve, its answer taken, the residual there.
    fn radial_linear(
        &mut self,
        plan: &Plan,
        w: &mut Work<S>,
        around: Around<'_, S>,
        report: &mut Report,
    ) -> Option<()> {
        report.iterations = 1;
        self.counts.stamps += 1;
        self.counts.factorisations += 1;
        self.radial_forward(plan, w, Pass::Full)?;
        self.radial_backward(plan, w, Pass::Full)?;
        core::mem::swap(&mut self.x, &mut w.next);
        // The residual at the answer, every node's, from the branches as reduced: each node's flows to its parent
        // and its children at their potentials.
        let mut r = 0.0;
        for &u in &plan.order {
            if let Some(f) = w.flow.get_mut(u) {
                *f = S::ZERO;
            }
        }
        for &u in &plan.order {
            let (p, x) = (plan.parent.get(u).copied()?, self.x.get(u).copied()?);
            let up = if p == 0 {
                S::ZERO
            } else {
                *w.lin.up_g.get(u)? * (self.x.get(p).copied()? - x) + *w.lin.up_c.get(u)?
            };
            let d = self.domains.get(u)?;
            let leak = if d.conserves() {
                S::ZERO
            } else {
                S::real(d.gmin() + d.shunt_per_diagonal() * w.lin.diag.get(u)?.magnitude()) * x
            };
            let sum = *w.lin.shunt_g.get(u)? * x + *w.lin.shunt_b.get(u)? + *w.flow.get(u)? - up + leak;
            r = kn_math::det::max(r, sum.magnitude() * d.inv_flow_tolerance());
            if p != 0 {
                *w.flow.get_mut(p)? += up;
            }
        }
        report.residual = r;
        report.converged = r <= 1.0;
        if around.lean {
            self.residual_here = Some(r);
        }
        Some(())
    }

    /// The potentials of terminals `t` (local nodes), on the stack.
    fn potentials(&self, t: &[usize]) -> Option<[S; MOST_TERMINALS]> {
        let mut v = [S::ZERO; MOST_TERMINALS];
        for (vi, &node) in v.iter_mut().zip(t) {
            *vi = self.x.get(node).copied()?;
        }
        Some(v)
    }

    /// The nonlinear elements linearised where the iteration stands, each junction limited from its last point as the
    /// general solver's stamp limits it, and the points swapped as its `evaluate` swaps them. Whether a junction whose
    /// limit is its damping limited its step; `None` if an element broke its branches.
    fn radial_linearise(&mut self, plan: &Plan, w: &mut Work<S>, around: Around<'_, S>) -> Option<bool> {
        let mut limited = false;
        for &k in &plan.nonlinear {
            let (e, t) = (around.all.get(*self.elements.get(k)?)?.as_ref(), self.terms.get(k)?);
            let n = t.len();
            let before = self.potentials(t)?;
            let mut v = before;
            let limiting = e.limiting();
            let last = self.linearised.get(k)?;
            let mut at_x = false;
            if limiting != Limit::None && last.len() == n {
                e.limit(last, v.get_mut(..n)?);
                at_x = v != before;
                limited |= at_x && limiting == Limit::Junction;
            }
            if limiting != Limit::None {
                let trial = self.trial.get_mut(k)?;
                trial.clear();
                trial.extend_from_slice(v.get(..n)?);
            }
            let mut ev = Evaluated::at(e, around.ctx, v, n)?;
            if !holds(plan.shapes.get(k)?, &ev) {
                return None;
            }
            if at_x {
                let here = Evaluated::at(e, around.ctx, before, n)?;
                if !here.f.iter().all(|f| f.finite()) {
                    return None;
                }
                ev.fx = here.f;
            }
            w.nl.add(plan.edges.get(*plan.spans.get(k)?..*plan.spans.get(k + 1)?)?, &plan.parent, &ev)?;
        }
        core::mem::swap(&mut self.linearised, &mut self.trial);
        Some(limited)
    }

    /// The forward pass, leaves first: each of the pass's nodes' scaled residual where the iteration stands (every
    /// node's at the first iteration, from the flows as evaluated; after it the dirty nodes', from the branches as
    /// reduced, each clean subtree at its own balance), and its reduction onto its parent. The largest residual;
    /// `None` if a node is missing.
    #[expect(clippy::indexing_slicing, reason = "every node index in plan is verified < len before the loop")]
    fn radial_forward(&self, plan: &Plan, w: &mut Work<S>, pass: Pass) -> Option<f64> {
        let len = self.x.len();
        if self.domains.len() < len
            || plan.parent.len() < len
            || plan.dirty.len() < len
            || w.lin.up_g.len() < len
            || w.nl.up_g.len() < len
            || w.base_g.len() < len
            || w.red_g.len() < len
            || w.a.len() < len
            || w.b.len() < len
            || w.next.len() < len
            || w.flow.len() < len
        {
            return None;
        }
        let nodes: &[usize] = if pass == Pass::Full { &plan.order } else { &plan.dirty_order };
        if pass == Pass::Full {
            for v in [&mut w.base_g, &mut w.base_b, &mut w.red_g, &mut w.red_b] {
                v.fill(S::ZERO);
            }
        } else {
            for &u in nodes {
                w.red_g[u] = S::ZERO;
                w.red_b[u] = S::ZERO;
                w.flow[u] = S::ZERO;
            }
        }
        let one = S::real(1.0);
        let mut r = 0.0;
        for &u in nodes {
            let d = self.domains[u];
            let x = self.x[u];
            let p = plan.parent[u];
            let shunt = if d.conserves() {
                S::ZERO
            } else {
                let y = w.lin.diag[u] + w.nl.diag[u];
                S::real(d.gmin() + d.shunt_per_diagonal() * y.magnitude())
            };
            let (shunt_g, shunt_b) = (w.lin.shunt_g[u], w.lin.shunt_b[u]);
            let (base_g, base_b) = (w.base_g[u], w.base_b[u]);
            let sum = if pass == Pass::Full {
                w.lin.sums[u] + w.nl.sums[u] + shunt * x
            } else {
                let up = if p == 0 { S::ZERO } else { w.lin.up_g[u] * (self.x[p] - x) + w.lin.up_c[u] };
                if p != 0 {
                    w.flow[p] += up;
                }
                (shunt_g + base_g + shunt) * x + shunt_b + base_b + w.flow[u] - up + w.nl.sums[u]
            };
            r = kn_math::det::max(r, sum.magnitude() * d.inv_flow_tolerance());
            let load_g = shunt_g + w.nl.shunt_g[u] + shunt + base_g + w.red_g[u];
            let load_b = shunt_b + w.nl.shunt_b[u] + base_b + w.red_b[u];
            if p == 0 {
                w.next[u] = -load_b / load_g;
                continue;
            }
            let g = w.lin.up_g[u] + w.nl.up_g[u];
            let c = w.lin.up_c[u] + w.nl.up_c[u];
            let inv_d = one / (g + load_g);
            let a = g * inv_d;
            w.a[u] = a;
            w.b[u] = (c - load_b) * inv_d;
            let cg = a * load_g;
            let cb = if c == S::ZERO { a * load_b } else { (g * load_b + load_g * c) * inv_d };
            if plan.dirty[u] {
                w.red_g[p] += cg;
                w.red_b[p] += cb;
            } else {
                w.base_g[p] += cg;
                w.base_b[p] += cb;
            }
        }
        Some(r)
    }

    /// The backward pass, roots first: each of the pass's nodes back-substituted into `w.next`, its step kept in
    /// `w.step`. Whether every step is within its potential's tolerance, as the general solver tests its step; `None`
    /// if a potential is not finite.
    #[expect(clippy::indexing_slicing, reason = "every node index in plan is verified < len before the loop")]
    fn radial_backward(&self, plan: &Plan, w: &mut Work<S>, pass: Pass) -> Option<bool> {
        let len = self.x.len();
        if self.domains.len() < len
            || plan.parent.len() < len
            || w.a.len() < len
            || w.b.len() < len
            || w.next.len() < len
            || w.step.len() < len
        {
            return None;
        }
        let nodes: &[usize] = if pass == Pass::Full { &plan.order } else { &plan.dirty_order };
        let mut small = true;
        for &u in nodes.iter().rev() {
            let p = plan.parent[u];
            let next = if p == 0 { w.next[u] } else { w.a[u] * w.next[p] + w.b[u] };
            if !next.finite() {
                return None;
            }
            w.next[u] = next;
            let x = self.x[u];
            let s = next - x;
            w.step[u] = s;
            small &= s.magnitude() <= self.domains[u].potential_tolerance() + 1e-9 * (x + s).magnitude();
        }
        Some(small)
    }

    /// At a stop after the first iteration: each clean node put where its parent's potential takes it, and whether its
    /// step (its parent's times its gain) is within its tolerance too.
    #[expect(clippy::indexing_slicing, reason = "every node index in plan is verified < len before the loop")]
    fn radial_settle(&mut self, plan: &Plan, w: &mut Work<S>) -> bool {
        let len = self.x.len();
        if self.domains.len() < len
            || plan.parent.len() < len
            || w.a.len() < len
            || w.b.len() < len
            || w.step.len() < len
        {
            return false;
        }
        let mut small = true;
        for &u in &plan.clean_settle {
            let p = plan.parent[u];
            if p == 0 {
                w.step[u] = S::ZERO;
                continue;
            }
            let a = w.a[u];
            let x = a * self.x[p] + w.b[u];
            let s = a * w.step[p];
            self.x[u] = x;
            w.step[u] = s;
            small &= s.magnitude() <= self.domains[u].potential_tolerance() + 1e-9 * (x + s).magnitude();
        }
        small
    }
}
