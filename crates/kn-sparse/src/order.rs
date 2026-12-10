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
    // The uneliminated unknowns by (degree, index): the least degree first, the lowest index among equals, found
    // in O(log n) instead of a scan of every unknown at every elimination (which made a 10,000-node harness's first
    // factorisation take 150 ms).
    let mut queue: BTreeSet<(usize, usize)> = adj.iter().enumerate().map(|(i, s)| (s.len(), i)).collect();
    let mut order = Vec::with_capacity(n);
    while let Some((_, v)) = queue.pop_first() {
        let neighbours: Vec<usize> = adj.get(v).map(|s| s.iter().copied().collect()).unwrap_or_default();
        // Eliminating v joins its neighbours into a clique.
        for &a in &neighbours {
            if let Some(s) = adj.get_mut(a) {
                queue.remove(&(s.len(), a));
                s.remove(&v);
                s.extend(neighbours.iter().copied().filter(|&b| b != a));
                queue.insert((s.len(), a));
            }
        }
        if let Some(s) = adj.get_mut(v) {
            s.clear();
        }
        order.push(v);
    }
    order
}

#[cfg(test)]
mod tests;
