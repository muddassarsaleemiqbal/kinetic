//! Minimum-degree ordering on a symmetric pattern.

use std::collections::BTreeSet;

/// A fill-reducing elimination order for `n` unknowns whose pattern holds `pairs` (both directions are taken).
/// Returns `order[k]` = the unknown eliminated `k`-th.
pub(crate) fn minimum_degree(n: usize, pairs: &[(usize, usize)]) -> Vec<usize> {
    let mut adj: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
    for &(a, b) in pairs {
        if a != b && a < n && b < n {
            if let Some(s) = adj.get_mut(a) {
                s.insert(b);
            }
            if let Some(s) = adj.get_mut(b) {
                s.insert(a);
            }
        }
    }
    let mut done = vec![false; n];
    let mut order = Vec::with_capacity(n);
    for _ in 0..n {
        // The uneliminated unknown of least degree, lowest index first.
        let mut best: Option<(usize, usize)> = None;
        for (i, s) in adj.iter().enumerate() {
            if done.get(i).copied().unwrap_or(true) {
                continue;
            }
            if best.is_none_or(|(_, d)| s.len() < d) {
                best = Some((i, s.len()));
            }
        }
        let Some((v, _)) = best else { break };
        let neighbours: Vec<usize> = adj.get(v).map(|s| s.iter().copied().collect()).unwrap_or_default();
        // Eliminating v joins its neighbours into a clique.
        for &a in &neighbours {
            if let Some(s) = adj.get_mut(a) {
                s.remove(&v);
                s.extend(neighbours.iter().copied().filter(|&b| b != a));
            }
        }
        if let Some(s) = adj.get_mut(v) {
            s.clear();
        }
        if let Some(d) = done.get_mut(v) {
            *d = true;
        }
        order.push(v);
    }
    order
}
