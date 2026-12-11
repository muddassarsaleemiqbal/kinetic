//! The network split into its connected components, and Newton's method run on each (see `component`).

use rayon::prelude::*;

use super::component::{Around, Component};
use super::{Network, Report};
use crate::Scalar;
use kn_sparse::SolveError;

impl<S: Scalar> Network<S> {
    /// The components and their symbolic factorisations for the present topology, built if missing. Returns
    /// whether they were rebuilt.
    fn ensure_components(&mut self) -> bool {
        if self.built {
            return false;
        }
        let count = self.domains.len();
        let mut sets = kn_math::UnionFind::new(count);
        for e in &self.elements {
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
        for n in 1..count {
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
        let around = Around { all: &self.elements, ctx: &self.ctx, max_iterations: self.settings.max_iterations };
        let x = &self.x;
        let solve = |c: &mut Component<S>| {
            c.gather(x);
            if pick(c, around) {
                Some(c.newton(around))
            } else {
                c.converged = true;
                None
            }
        };
        let results: Vec<Option<Result<Report, SolveError>>> = if self.components.len() > 1 {
            self.components.par_iter_mut().map(solve).collect()
        } else {
            self.components.iter_mut().map(solve).collect()
        };
        for c in &self.components {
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
        self.newton_where(|c, _| {
            c.start.clone_from(&c.x);
            c.commit_dt = None;
            true
        })
    }
}
