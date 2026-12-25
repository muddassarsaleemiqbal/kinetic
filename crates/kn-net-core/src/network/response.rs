//! A device's sensitivity to its own currents (`crate::norton`): after a solve, how its terminal potentials move when
//! it pushes more flow out of its terminals, everything else in the network held, `Δv = G⁻¹ Δi` with `G` the step's
//! own Jacobian (the device's own stamp in it), solved along its terminals' paths in the elimination tree alone
//! (`Lu::solve_at`, as a port's line is in `ports.rs`).

use super::Network;
use crate::Scalar;
use crate::element::{Element, Handle};

/// Room made at once for the rows on an element's paths, so that they are not moved as they are found.
const PATHS: usize = 64;

impl<S: Scalar> Network<S> {
    /// After [`Network::solve`]: the change in element `handle`'s terminal potentials (`out`, one a terminal) when
    /// `injection[k]` more flows out of it into terminal `k`'s node, the rest of the network held, by the step's own
    /// factorisation. A terminal on the reference stays at zero. Returns `false`, with `out` all zero, when the
    /// element's part was not solved with its factorisation kept at the answer: an element must declare itself
    /// [`Element::sensitive`] for its part to be.
    pub fn response<T: Element<S>>(&self, handle: Handle<T>, injection: &[S], out: &mut Vec<S>) -> bool {
        let n = self.elements.get(handle.index).map_or(0, |e| e.terminals().len());
        out.clear();
        out.resize(n, S::ZERO);
        let sensitive = self.elements.get(handle.index).is_some_and(|e| e.sensitive());
        let Some(c) = self.owner.get(handle.index).and_then(|&c| self.components.get(c)) else { return false };
        if !sensitive || !c.ports {
            return false;
        }
        let Some(terms) = c.elements.binary_search(&handle.index).ok().and_then(|k| c.terms.get(k)) else {
            return false;
        };
        // One right-hand side entry a node: terminals on one node add.
        let mut at: Vec<(usize, S)> = Vec::with_capacity(n);
        for (&t, &i) in terms.iter().zip(injection) {
            if t == 0 {
                continue;
            }
            match at.iter_mut().find(|(row, _)| *row == t - 1) {
                Some(entry) => entry.1 += i,
                None => at.push((t - 1, i)),
            }
        }
        let (mut y, mut rows) = (Vec::new(), Vec::with_capacity(c.lu.len().min(PATHS)));
        c.lu.solve_at(&mut at, &mut y, &mut rows);
        for (o, &t) in out.iter_mut().zip(terms) {
            if t != 0
                && let Some(&(_, x)) = at.iter().find(|(row, _)| *row == t - 1)
            {
                *o = x;
            }
        }
        true
    }
}
