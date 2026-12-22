//! A Kron block (`lod-networks.md` §3): a network's linear interior eliminated exactly, leaving the boundary's own
//! system, `Y_red = Y_bb − Y_bi Y_ii⁻¹ Y_ib` and `I_red = I_b − Y_bi Y_ii⁻¹ I_i` (Kron 1939), with the interior's
//! values restored exactly from any boundary solution. Which candidates are eliminated is bounded by their degree as
//! the elimination goes (Tinney and Walker, *Direct solutions of sparse network equations by optimally ordered
//! triangular factorization*, Proc. IEEE 55(11), 1967): a node is taken, fewest neighbours first, only while it has at
//! most [`MOST_DEGREE`], so series chains, tees and four-way manifolds go and busbars stay, and the reduced matrix never
//! grows denser than the network it replaces by more than six new couplings a node. An interior with few boundary nodes
//! (a street between two breakers) is better taken whole, however its nodes join: the caller gives the bound.

use std::collections::BTreeSet;

use kn_sparse::{Scalar, Schur, SolveError};

/// The most neighbours a node may have, as the elimination goes, to be eliminated from an interior of any shape.
pub const MOST_DEGREE: usize = 4;

/// A network's linear interior eliminated.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct KronBlock<S: Scalar> {
    interior: Vec<usize>,
    boundary: Vec<usize>,
    schur: Schur<S>,
}

/// The nodes to eliminate from `candidates` in the `n`-node network whose matrix has entries at `pairs`: repeatedly
/// the candidate with the fewest neighbours (the lowest index on a tie), while it has at most `most`, its
/// neighbours then joined to each other as its elimination joins them. Ascending.
fn chosen(n: usize, pairs: &[(usize, usize)], candidates: &[usize], most: usize) -> Vec<usize> {
    if most >= n {
        let mut all: Vec<usize> = candidates.iter().copied().filter(|&c| c < n).collect();
        all.sort_unstable();
        all.dedup();
        return all;
    }
    let mut near: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
    for &(a, b) in pairs {
        if a != b {
            near.get_mut(a).into_iter().for_each(|s| {
                s.insert(b);
            });
            near.get_mut(b).into_iter().for_each(|s| {
                s.insert(a);
            });
        }
    }
    let mut open: BTreeSet<usize> = candidates.iter().copied().filter(|&c| c < n).collect();
    let mut out = Vec::new();
    loop {
        let next = open.iter().map(|&c| (near.get(c).map_or(0, BTreeSet::len), c)).min();
        let Some((_, k)) = next.filter(|(d, _)| *d <= most) else { break };
        open.remove(&k);
        out.push(k);
        let around: Vec<usize> = near.get(k).map(|s| s.iter().copied().collect()).unwrap_or_default();
        for &a in &around {
            if let Some(s) = near.get_mut(a) {
                s.remove(&k);
                s.extend(around.iter().copied().filter(|&b| b != a));
            }
        }
        if let Some(s) = near.get_mut(k) {
            s.clear();
        }
    }
    out.sort_unstable();
    out
}

impl<S: Scalar> KronBlock<S> {
    /// Reduces the `n`-node network whose matrix is `entries` (row, column, value; repeated entries add), eliminating
    /// of `candidates` every node with at most `most` neighbours as the elimination goes ([`MOST_DEGREE`]; `usize::MAX` takes them all): the nodes touched only by linear, time-invariant elements, with no
    /// port, switch, protection near its trip or probe on them (§3.1).
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] if the interior cannot be factorised (a node no conductance reaches).
    pub fn new(n: usize, entries: &[(usize, usize, S)], candidates: &[usize], most: usize) -> Result<Self, SolveError> {
        let pairs: Vec<(usize, usize)> = entries.iter().map(|&(r, c, _)| (r, c)).collect();
        let interior = chosen(n, &pairs, candidates, most);
        let boundary: Vec<usize> = (0..n).filter(|k| interior.binary_search(k).is_err()).collect();
        let schur = Schur::eliminate(n, entries, (&interior, &boundary))?;
        Ok(Self { interior, boundary, schur })
    }

    /// Reduces the same network again, its matrix now `entries`: the same nodes eliminated and kept.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] if the interior cannot be factorised now; the block is then as it was.
    pub fn again(&mut self, entries: &[(usize, usize, S)]) -> Result<(), SolveError> {
        let n = self.interior.len() + self.boundary.len();
        self.schur = Schur::eliminate(n, entries, (&self.interior, &self.boundary))?;
        Ok(())
    }

    /// The eliminated nodes, ascending.
    #[must_use]
    pub fn interior(&self) -> &[usize] {
        &self.interior
    }

    /// The nodes kept, ascending: the reduced system's unknowns in this order.
    #[must_use]
    pub fn boundary(&self) -> &[usize] {
        &self.boundary
    }

    /// The reduced matrix's entries, `(row, column, value)` in the boundary's order.
    #[must_use]
    pub fn reduced(&self) -> &[(usize, usize, S)] {
        self.schur.reduced()
    }

    /// The boundary's injections with the interior's carried onto them, from every node's injection.
    #[must_use]
    pub fn injection(&self, injections: &[S]) -> Vec<S> {
        let pick =
            |set: &[usize]| set.iter().map(|&k| injections.get(k).copied().unwrap_or(S::ZERO)).collect::<Vec<_>>();
        self.schur.injection(&pick(&self.boundary), &pick(&self.interior))
    }

    /// Every node's value from the boundary's solution (in [`KronBlock::boundary`]'s order) and every node's
    /// injection: the boundary's as given, the interior's restored exactly.
    #[must_use]
    pub fn restore(&self, solution: &[S], injections: &[S]) -> Vec<S> {
        let interior: Vec<S> = self.interior.iter().map(|&k| injections.get(k).copied().unwrap_or(S::ZERO)).collect();
        let inside = self.schur.restore(solution, &interior);
        let n = self.interior.len() + self.boundary.len();
        let mut out = vec![S::ZERO; n];
        for (&k, &v) in self.boundary.iter().zip(solution) {
            if let Some(x) = out.get_mut(k) {
                *x = v;
            }
        }
        for (&k, &v) in self.interior.iter().zip(&inside) {
            if let Some(x) = out.get_mut(k) {
                *x = v;
            }
        }
        out
    }
}
