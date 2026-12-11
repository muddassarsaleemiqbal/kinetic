//! Fill-reducing orderings on a symmetric pattern: exact minimum degree for small patterns, approximate minimum
//! degree (AMD) for large ones.

use std::collections::BTreeSet;

/// Unknowns from which a pattern is ordered by AMD.
pub const AMD_FROM: usize = 2_000;

/// A fill-reducing elimination order for `n` unknowns whose pattern holds `pairs`: [`minimum_degree`] below
/// [`AMD_FROM`] unknowns, [`approximate_minimum_degree`] from there. AMD's degree bounds and quotient graph find an order
/// about a hundred times faster than the exact degrees on a 10,000-node mesh, and with about a fifth fewer
/// multiply-subtracts in its factorisation (the crate audit of 2026-12-11), where the exact degrees' ties broken by the
/// lowest index fill a grid worse. On small, chain-like networks (a hydraulic rig) the two orders cost the same, and
/// the exact one's memory order refactorises faster.
pub fn fill_reducing(n: usize, pairs: &[(usize, usize)]) -> Vec<usize> {
    if n >= AMD_FROM && std::env::var_os("AMDOFF").is_none()
        && let Some(order) = approximate_minimum_degree(n, pairs)
    {
        return order;
    }
    minimum_degree(n, pairs)
}

/// The approximate minimum degree order (Amestoy, Davis & Duff, "An approximate minimum degree ordering algorithm",
/// *SIAM J. Matrix Anal. Appl.* 17(4), 1996), from the `amd` crate (a port of SuiteSparse's AMD, BSD-3): `order[k]`
/// the unknown eliminated `k`-th, or `None` if it could not order the pattern. Its arithmetic is integer but for one
/// square root, exactly rounded everywhere, so its order is the same on every machine.
pub fn approximate_minimum_degree(n: usize, pairs: &[(usize, usize)]) -> Option<Vec<usize>> {
    // Each column's rows, both directions, sorted and without the diagonal: the compressed columns AMD reads.
    let mut columns: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &(a, b) in pairs.iter().filter(|&&(a, b)| a != b && a < n && b < n) {
        columns.get_mut(a)?.push(b);
        columns.get_mut(b)?.push(a);
    }
    let (mut starts, mut rows) = (Vec::with_capacity(n + 1), Vec::new());
    starts.push(0);
    for c in &mut columns {
        c.sort_unstable();
        c.dedup();
        rows.extend_from_slice(c);
        starts.push(rows.len());
    }
    let (order, _, _) = amd::order(n, &starts, &rows, &amd::Control::default()).ok()?;
    (order.len() == n).then_some(order)
}

/// A fill-reducing elimination order for `n` unknowns whose pattern holds `pairs` (both directions are taken).
/// Returns `order[k]` = the unknown eliminated `k`-th.
pub fn minimum_degree(n: usize, pairs: &[(usize, usize)]) -> Vec<usize> {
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
