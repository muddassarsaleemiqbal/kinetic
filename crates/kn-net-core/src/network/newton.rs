//! The network split into its connected components, and Newton's method run on each (see `component`).

use rayon::prelude::*;

use super::component::{Around, Component};
use super::{Network, Report};
use crate::Scalar;
use kn_sparse::SolveError;

/// The work, elements stamped, from which the parts are shared out over the threads: under it they are done before another thread has woken.
/// A hill's eight hundred vehicles, each with five oil lines all but one of them at rest, spent 85 µs a vehicle on waking threads
/// for 5 of work (`docs/decisions.md` §1545).
const SHARED: usize = 256;

/// The parts solved in an order that starts the heaviest first: those handed out to change since the
/// last solve, then by their last Newton solve's work (iterations times unknowns), one part a task, so the longest
/// solves do not start last. Each part's solve is its own whatever thread runs it, so the answers are the same bit for
/// bit; a commit's parts with nothing to do (see `newton_where`) take no task at all.
fn schedule<S: Scalar, F>(
    components: &mut [Component<S>],
    in_solve: bool,
    parallel: bool,
    solve: &F,
) -> Vec<Option<Result<Report, SolveError>>>
where
    F: Fn(&mut Component<S>) -> Option<Result<Report, SolveError>> + Sync,
{
    let n = components.len();
    let mut out: Vec<Option<Result<Report, SolveError>>> = vec![None; n];
    let mut work: Vec<(usize, &mut Component<S>)> = Vec::with_capacity(n);
    for (i, c) in components.iter_mut().enumerate() {
        let idle = !in_solve && c.residual_here.is_some_and(|r| r <= 1.0);
        if idle {
            c.idle = true;
            c.picked = false;
            c.converged = true;
        } else {
            work.push((i, c));
        }
    }
    if in_solve {
        work.sort_by_key(|(i, c)| {
            let cost = u64::from(c.last_iterations.max(1)) * u64::try_from(c.nodes.len()).unwrap_or(u64::MAX);
            (core::cmp::Reverse(c.hot), core::cmp::Reverse(cost), *i)
        });
    }
    let stamps = |c: &Component<S>| {
        let turns = usize::try_from(c.last_iterations.max(1)).unwrap_or(usize::MAX);
        if in_solve && c.skipped { 0 } else { turns.saturating_mul(c.elements.len()) }
    };
    let worth = || work.iter().fold(0_usize, |all, (_, c)| all.saturating_add(stamps(c))) >= SHARED;
    let done: Vec<(usize, Option<Result<Report, SolveError>>)> = if parallel && work.len() > 1 && worth() {
        work.into_par_iter().with_max_len(1).map(|(i, c)| (i, solve(c))).collect()
    } else {
        work.into_iter().map(|(i, c)| (i, solve(c))).collect()
    };
    for (i, r) in done {
        if let Some(slot) = out.get_mut(i) {
            *slot = r;
        }
    }
    if in_solve {
        for c in components.iter_mut() {
            c.hot = false;
        }
    }
    out
}

impl<S: Scalar> Network<S> {
    /// The components and their symbolic factorisations for the present topology, built if missing. Returns
    /// whether they were rebuilt.
    fn ensure_components(&mut self) -> bool {
        if self.built {
            return false;
        }
        let count = self.domains.len();
        let mut sets = kn_math::UnionFind::new(count);
        let parked = |g: usize| self.parked.get(g).copied().unwrap_or(false);
        // A node no element joins has no equation: it keeps its potential, and no part is made for it (a reduced
        // street's interior is nineteen nodes in twenty of a town's grid).
        let mut joined = vec![false; count];
        for (_, e) in self.elements.iter().enumerate().filter(|(g, _)| !parked(*g)) {
            for t in e.terminals() {
                if let Some(j) = joined.get_mut(t.0) {
                    *j = true;
                }
            }
            let mut terminals = e.terminals().iter().filter(|t| t.0 != 0);
            if let Some(first) = terminals.next() {
                for t in terminals {
                    sets.join(first.0, t.0);
                }
            }
        }
        // Components are numbered in the order of their lowest node, and keep their nodes in the network's order.
        let mut index = vec![usize::MAX; count];
        let mut nodes: Vec<Vec<usize>> = Vec::new();
        let mut local = vec![0; count];
        for n in (1..count).filter(|&n| joined.get(n).copied().unwrap_or(false)) {
            let r = sets.find(n);
            let Some(&known) = index.get(r) else { continue };
            let c = if known == usize::MAX {
                nodes.push(Vec::new());
                let c = nodes.len() - 1;
                if let Some(slot) = index.get_mut(r) {
                    *slot = c;
                }
                c
            } else {
                known
            };
            if let Some(list) = nodes.get_mut(c) {
                list.push(n);
                if let Some(l) = local.get_mut(n) {
                    *l = list.len();
                }
            }
        }
        let mut elements: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
        self.owner = self
            .elements
            .iter()
            .enumerate()
            .map(|(g, e)| {
                if parked(g) {
                    return usize::MAX;
                }
                let first = e.terminals().iter().find(|t| t.0 != 0);
                let c = first.and_then(|t| index.get(sets.find(t.0)).copied()).unwrap_or(usize::MAX);
                if let Some(list) = elements.get_mut(c) {
                    list.push(g);
                }
                c
            })
            .collect();
        // Each component's order and symbolic factorisation are its own, so they are found side by side: 352
        // harnesses in a row were a 73 ms first frame.
        let (all, domains) = (&self.elements, &self.domains);
        self.components =
            nodes.into_par_iter().zip(elements).map(|(n, e)| Component::new(n, e, all, domains, &local)).collect();
        for (g, &m) in self.moved.iter().enumerate() {
            if m && let Some(c) = self.owner.get(g).and_then(|&c| self.components.get_mut(c)) {
                c.ports = true;
            }
        }
        // A device that asks for its sensitivity (`Network::response`) keeps its part's factorisation at the answer.
        for (g, e) in self.elements.iter().enumerate() {
            if e.sensitive()
                && let Some(c) = self.owner.get(g).and_then(|&c| self.components.get_mut(c))
            {
                c.ports = true;
            }
        }
        self.awake.clear();
        if self.parked.contains(&true) {
            self.awake.extend((0..self.elements.len()).filter(|&g| !parked(g)));
        }
        self.store_elements.clear();
        for (g, e) in self.elements.iter().enumerate() {
            if let Some(super::Store(s)) = e.store().filter(|_| !parked(g)) {
                self.store_elements.push((g, s));
            }
        }
        self.motion_rhs = self.components.iter().map(|c| vec![S::ZERO; c.nodes.len()]).collect();
        self.motion_dirty = vec![false; self.components.len()];
        self.new_parts();
        self.built = true;
        true
    }

    /// Newton's method from the last potentials on every component that `pick` selects, side by side; the
    /// potentials go back into the network's. The report's iterations are their sum, the work done.
    pub(super) fn newton_where(
        &mut self,
        pick: impl Fn(&mut Component<S>, Around<'_, S>) -> bool + Sync,
    ) -> Result<Report, SolveError> {
        let refactored = self.ensure_components();
        let around = Around::new(&self.elements, &self.ctx, &self.settings);
        let x = &self.x;
        let in_solve = self.in_solve;
        let solve = |c: &mut Component<S>| {
            // A part skipped as latent whose residual is known is where it was: nothing to gather or check.
            c.idle = c.skipped && c.residual_here.is_some();
            if c.idle {
                c.picked = false;
                c.converged = true;
                return None;
            }
            c.gather(x);
            c.picked = pick(c, around);
            if c.picked {
                Some(c.newton(around))
            } else {
                c.converged = true;
                None
            }
        };
        let results = schedule(&mut self.components, in_solve, self.settings.parallel, &solve);
        for c in self.components.iter().filter(|c| !c.idle) {
            c.scatter(&mut self.x);
        }
        let mut report = Report { converged: true, refactored, ..Report::default() };
        for (c, r) in self.components.iter().zip(results) {
            report.unknowns += c.lu.len();
            report.stored += c.lu.stored();
            match r {
                None => {}
                Some(Ok(r)) => {
                    report.iterations += r.iterations;
                    report.converged &= r.converged;
                    report.residual = kn_math::det::max(report.residual, r.residual);
                }
                // A part whose matrix could not be factorised is left unconverged (`Component::newton`), to be
                // stepped short like any other that did not converge; the others keep their answers. Its error
                // was the whole network's, before any part's potentials or lines were kept (the round 10a review,
                // finding 5).
                Some(Err(_)) => {
                    report.converged = false;
                    report.singular += 1;
                    report.residual = f64::INFINITY;
                }
            }
        }
        Ok(report)
    }

    /// Newton's method on every component from the last potentials, the step's start (each component's
    /// [`Component::start`]).
    pub(super) fn newton(&mut self) -> Result<Report, SolveError> {
        let rebuilt = self.ensure_components();
        if rebuilt {
            self.note_steady();
        }
        if self.settings.latency {
            self.compare_touches();
        }
        self.choose_skipped();
        self.in_solve = true;
        let report = self.newton_where(|c, _| {
            c.start.clone_from(&c.x);
            c.commit_dt = None;
            !c.skipped
        });
        self.in_solve = false;
        let mut report = report?;
        report.refactored |= rebuilt;
        Ok(report)
    }
}
